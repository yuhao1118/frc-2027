// 上层流程：持有电梯、手臂、intake 的依赖和长期上下文，每周期执行阶段更新，并在 buildRootGraph 汇总唯一的根图。
// 根图的状态与转移按模式拆在 CoralGraph、AlgaeGraph、CoordinatorGraph；请求只排队，由根图消费。
// 阶段更新顺序：reef 上下文 → 到位判定 → 物料计时与清空样本 → 净空钳制与计时暂停 → 超时检查 → 三机构输出与日志。
package frc.robot.superstructure;

import frc.robot.controls.DriverControls;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.Arm.RollerState;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.Intake.PivotState;
import frc.robot.superstructure.MotionConstrainer.EffectiveGoals;
import frc.robot.superstructure.MotionConstrainer.MeasuredSnapshot;
import frc.robot.superstructure.ReefStrategy.ReefContext;
import frc.robot.superstructure.ReefStrategy.ReefSide;
import frc.robot.superstructure.StageTargetResolver.StageTarget;
import frc.robot.superstructure.SuperstructureState.CoralLevel;
import frc.robot.superstructure.SuperstructureState.StageTargets;
import frc.robot.superstructure.SuperstructureState.SystemState;
import java.util.EnumMap;
import java.util.Map;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.MathUtil;

/** 上层流程：长期存在，持有依赖和上下文；每次 OpMode.start 调一次 buildRootGraph 得到新的根图。 */
public final class Superstructure {
  /** 方向键请求的方向。 */
  public enum Dpad {
    UP,
    DOWN,
    LEFT,
    RIGHT
  }

  /** 故障具体原因（运动/物料/断连），日志与诊断用。 */
  public enum FaultReason {
    NONE,
    DISABLED,
    MECHANISM_DISCONNECT,
    MOTION_TIMEOUT_ELEVATOR,
    MOTION_TIMEOUT_ARM,
    MOTION_TIMEOUT_INTAKE,
    MATERIAL_TIMEOUT
  }

  // SIDE_CHANGE 子阶段：当前侧收好 → 抬到竖直并提交新侧 → 新侧收好。
  private enum SideChangePhase {
    CURRENT_SAFE,
    UP,
    NEW_SAFE
  }

  private final Elevator elevator;
  private final Arm arm;
  private final Intake intake;
  private final DriverControls controls;
  private final DoubleSupplier clock;
  private final Supplier<Pose2d> poseSupplier;
  private final BooleanSupplier allianceKnownSupplier;
  private final BooleanSupplier preciseSupplier;
  private final Supplier<Translation2d> reefCenterSupplier;
  private final BooleanSupplier teleopSupplier;
  private final SelectionState selection = new SelectionState();
  private final StageTiming stageTiming = new StageTiming();
  private final MaterialConfirmation material = new MaterialConfirmation();

  private SideChangePhase sideChangePhase = SideChangePhase.CURRENT_SAFE;

  private SystemState state = SystemState.CORAL_IDLE;
  private StageTarget stageTarget = new StageTarget(ElevatorConfig.DOWN, Math.PI, 0.0);

  // 启动待机：首次使能且尚未执行机构动作时 arm 保持 UP。第一次机构动作后清除。
  private boolean startupIdle = true;

  private boolean faultLatched;
  // 本周期检测到故障：根图据此从任何状态转入停止状态。
  private boolean faulted;
  private FaultReason faultReason = FaultReason.NONE;

  // reef 感知：动作链锁定的 reef 侧；reef 净空钳制只在 Coral L2–L4 得分链及其安全回收期间生效。
  private boolean reefSideLocked;
  private ReefSide lockedReefSide = ReefSide.NEITHER;
  private boolean reefClampActive;
  // 本周期 live reef 上下文（净空钳制与放置距离门用）。
  private ReefContext liveReef = ReefContext.invalid();

  // 定位等待入口快照：等待开始存一次、结束清除；等待期间 effective 始终用它，不追随实测。
  private EffectiveGoals waitSnapshot;
  // 本周期应用的 effective 目标（测试观测用）。
  private EffectiveGoals currentEff;

  // 当前动作身份：动作键，用于释放判定与日志。
  private ActionKey activeHoldKey = ActionKey.NONE;
  // 上一周期实际 roller（ObservationValid 与清空样本用）。
  private RollerState lastActualArmRoller = RollerState.OFF;
  private Intake.RollerState lastActualIntakeRoller = Intake.RollerState.OFF;

  // 本周期缓存。
  private double currentNow;
  private boolean currentReady;

  // 状态之间的两个交接标记。
  // settled：进入状态后的第一个周期为假，按键转移因此不会在进入的那个周期触发。
  private boolean settled;
  // completedExit：上一个状态的命令以完成方式结束；以完成方式进入 Idle 状态即视为动作完成。
  private boolean completedExit;

  // 当前根图里各状态对应的图节点。
  private final Map<SystemState, State> states = new EnumMap<>(SystemState.class);

  public Superstructure(
      Elevator elevator,
      Arm arm,
      Intake intake,
      DriverControls controls,
      DoubleSupplier clock,
      Supplier<Pose2d> poseSupplier,
      BooleanSupplier allianceKnownSupplier,
      BooleanSupplier preciseSupplier,
      Supplier<Translation2d> reefCenterSupplier,
      BooleanSupplier teleopSupplier) {
    this.elevator = elevator;
    this.arm = arm;
    this.intake = intake;
    this.controls = controls;
    this.clock = clock;
    this.poseSupplier = poseSupplier;
    this.allianceKnownSupplier = allianceKnownSupplier;
    this.preciseSupplier = preciseSupplier;
    this.reefCenterSupplier = reefCenterSupplier;
    this.teleopSupplier = teleopSupplier;
  }

  // ===== 请求：只排队，由根图消费 =====

  /** X 请求：切换 Coral 和 Algae 模式，保留归属。Idle 状态当周期提交，动作中先安全回收再提交。 */
  public void requestModeToggle() {
    selection.requestModeToggle();
  }

  /** 方向键请求：Coral 模式选 L1 到 L4，Algae 模式选取料高度或得分目标。 */
  public void requestDpad(Dpad direction) {
    if (selection.mode() == SuperstructureState.Mode.CORAL) {
      requestCoralLevel(direction);
    } else {
      requestAlgaeSelection(direction);
    }
  }

  private void requestCoralLevel(Dpad direction) {
    switch (direction) {
      case UP -> selection.requestCoralLevel(CoralLevel.L4);
      case LEFT -> selection.requestCoralLevel(CoralLevel.L3);
      case DOWN -> selection.requestCoralLevel(CoralLevel.L2);
      case RIGHT -> selection.requestCoralLevel(CoralLevel.L1);
    }
  }

  private void requestAlgaeSelection(Dpad direction) {
    switch (direction) {
      case UP -> selection.requestAlgaeHeight(SuperstructureState.AlgaePickupHeight.HIGH);
      case DOWN -> selection.requestAlgaeHeight(SuperstructureState.AlgaePickupHeight.LOW);
      case LEFT -> selection.requestAlgaeTarget(SuperstructureState.AlgaeScoreTarget.PROCESSOR);
      case RIGHT -> selection.requestAlgaeTarget(SuperstructureState.AlgaeScoreTarget.BARGE);
    }
  }

  // ===== 根图 =====

  /** OpMode.start 调一次：构造新的根图。首次遥控使能从 Idle 开始；自动模式，或上一次根图被取消后，从停止状态开始。 */
  public Command buildRootGraph() {
    states.clear();
    StateMachine machine = new StateMachine("Superstructure");

    State stopped = machine.addState(stoppedCommand());
    states.put(SystemState.FAULT_LATCHED, stopped);
    var coral = new CoralGraph(this);
    var algae = new AlgaeGraph(this);
    var coordinator = new CoordinatorGraph(this);
    coral.addStates(machine);
    algae.addStates(machine);
    coordinator.addStates(machine);

    machine.setInitialState(states.get(startingState()));
    // 全局转移先声明：同一周期内多条转移同时成立时，先声明的生效。
    coordinator.declareGlobalTransitions(machine);
    coral.declareTransitions();
    algae.declareTransitions();
    coordinator.declareTransitions();

    // 外层只等待状态机；根图整体被取消时三机构零输出。状态之间交接不停输出。
    return Command.noRequirements(coroutine -> coroutine.await(machine))
        .whenCanceled(this::stopAll)
        .named("SuperstructureRoot");
  }

  // 首次遥控使能从 Idle 开始；自动模式或上一次根图被取消后（状态已是停止）从停止状态开始。
  private SystemState startingState() {
    if (state == SystemState.CORAL_IDLE && teleopSupplier.getAsBoolean()) {
      return SystemState.CORAL_IDLE;
    }
    return SystemState.FAULT_LATCHED;
  }

  /** 登记一个状态：命令占用三机构，离开只靠按键转移。 */
  void addStage(StateMachine machine, SystemState state, ActionKey holdKey) {
    addStage(machine, state, holdKey, () -> false);
  }

  /**
   * 登记一个状态。命令占用三机构：进入时锁定阶段目标，每周期先执行阶段更新，再判断本状态的完成条件； 完成时结束命令，下一状态由根图的完成转移选择，转入前的动作写在完成条件里。
   *
   * @param holdKey 该状态的动作键，用于释放判定与日志；CARRIED 表示沿用上一个状态的动作键
   * @param completes 完成条件，每周期在阶段更新之后判断
   */
  void addStage(
      StateMachine machine, SystemState state, ActionKey holdKey, BooleanSupplier completes) {
    states.put(state, machine.addState(stageCommand(state, holdKey, completes)));
  }

  private Command stageCommand(SystemState state, ActionKey holdKey, BooleanSupplier completes) {
    return Command.requiring(elevator, arm, intake)
        .executing(
            coroutine -> {
              enterStage(state, holdKey);
              while (true) {
                measureStage();
                if (faulted) {
                  // 故障当周期已零输出；停在这里，根图随即转入停止状态。
                  coroutine.park();
                } else {
                  // 顺序与转移前一致：先测量，再判断完成条件，最后写本周期输出。
                  boolean finished = completes.getAsBoolean();
                  writeStageOutputs();
                  if (finished) {
                    completedExit = true;
                    return;
                  }
                  coroutine.yield();
                  settled = true;
                }
              }
            })
        .named("Superstructure/" + state.name());
  }

  // 停止状态：三机构零输出。遥控使能、动作键全部松开过并出现新请求后回 Idle；自动模式停在这里。
  private Command stoppedCommand() {
    return Command.requiring(elevator, arm, intake)
        .executing(
            coroutine -> {
              state = SystemState.FAULT_LATCHED;
              while (!recoveryRequested()) {
                stopOutputs();
                coroutine.yield();
              }
              faulted = false;
            })
        .named("Superstructure/FAULT_LATCHED");
  }

  // 与迁移前的故障恢复一致：键全松才解除锁存，锁存解除后新请求触发恢复。
  private boolean recoveryRequested() {
    selection.clearActionCompletedIfKeysReleased(anyActionKeyHeld());
    boolean anyRequest = anyRequestKey();
    if (!anyRequest) {
      faultLatched = false;
    }
    // 停止状态不响应 X 和方向键。
    selection.discardPendingSelection();
    return teleopSupplier.getAsBoolean() && !faultLatched && anyRequest;
  }

  /** 当前根图里某个状态对应的节点。 */
  State stageState(SystemState state) {
    return states.get(state);
  }

  /** 除给定状态以外的全部节点；停止状态永远不在其中。 */
  State[] allExcept(SystemState... excluded) {
    return states.keySet().stream()
        .filter(id -> id != SystemState.FAULT_LATCHED)
        .filter(id -> !Set.of(excluded).contains(id))
        .map(states::get)
        .toArray(State[]::new);
  }

  // 按归属和当前模式选出的 Idle 节点，在转移发生时才读取。
  Supplier<State> idleState() {
    return () -> states.get(selection.idleForHeldPiece());
  }

  /** 按键转移的条件：进入状态后的第一个周期恒为假，之后才读取条件。 */
  BooleanSupplier onKey(BooleanSupplier condition) {
    return () -> settled && condition.getAsBoolean();
  }

  /** 动作键松开。 */
  BooleanSupplier keyReleased(ActionKey key) {
    return onKey(() -> !held(key));
  }

  /** Idle 类状态接受新请求的条件：动作完成标记已清除。 */
  BooleanSupplier request(BooleanSupplier condition) {
    return onKey(() -> !selection.isActionCompleted() && condition.getAsBoolean());
  }

  // ===== 状态命令的三个阶段 =====

  private void enterStage(SystemState next, ActionKey holdKey) {
    state = next;
    if (holdKey != ActionKey.CARRIED) {
      activeHoldKey = holdKey;
    }
    // 第一次进入动作状态后清除启动待机。
    if (startupIdle && !isNonActionState(next)) {
      startupIdle = false;
    }
    // 以完成方式进入 Idle 状态即动作完成：等所有动作键松开才接受新请求。
    boolean byCompletion = completedExit;
    completedExit = false;
    if (byCompletion && SelectionState.isIdleState(next)) {
      selection.markActionCompleted();
    }
    faulted = false;
    settled = false;
    currentNow = clock.getAsDouble();
    // reef 感知的得分链可能因定位不足暂时锁不了侧：保持原目标，等每周期的重解析。
    if (tryLockReefSide()) {
      resolveStageTarget();
    }
  }

  // 阶段的测量部分：到位判定、物料计时与清空样本、可运动时间、超时检查。检测到故障时置 faulted 并零输出。
  private void measureStage() {
    currentNow = clock.getAsDouble();
    liveReef = computeReefContext();
    if (!controls.connected()) {
      handleFault(FaultReason.DISABLED);
      return;
    }
    if (!elevator.connected() || !arm.connected() || !intake.connected()) {
      handleFault(FaultReason.MECHANISM_DISCONNECT);
      return;
    }
    selection.clearActionCompletedIfKeysReleased(anyActionKeyHeld());

    // 到位判定：reef 得分链中定位或联盟无效、侧未锁定时不算就绪。
    currentReady = stageTiming.stageReady(elevator, arm, intake, stageTarget, currentNow);
    if (localizationWaitActive()) {
      currentReady = false;
    }

    // 物料计时与清空样本：用上一周期实际 roller 和当前原始电流。
    material.update(
        currentNow,
        lastActualArmRoller,
        lastActualIntakeRoller,
        armObservationValid(),
        arm.rollerStatorCurrentAmps());
    // 物料清空确认后结束送料计时，防止跨阶段或等待净空时误超时。
    if (clearingConfirmedArm()) {
      material.resetFeed();
    }

    // 净空钳制下的有效目标与可运动时间：受限的机构暂停计时。
    EffectiveGoals effectiveForHold =
        computeEffectiveGoals(measuredSnapshot(), resolveCurrentTargets());
    boolean wait = localizationWaitActive();
    boolean armReefHeld = armReefHeldByClamp();
    boolean armHeld = wait || armReefHeld;
    // arm 被 reef 钳制、电梯的有效目标被抬高而无法到达阶段目标时，电梯同样无法到位。
    boolean elevatorHeld =
        wait
            || (armReefHeld
                && Math.abs(effectiveForHold.elevatorMeters() - stageTarget.elevatorMeters())
                    > 1e-9);
    stageTiming.tick(currentNow, elevatorHeld, armHeld, wait);
    if (wait) {
      // 定位等待期间不送料，也不累计送料时间。
      material.resetFeed();
    }
    FaultReason timeout = checkTimeouts();
    if (timeout != FaultReason.NONE) {
      handleFault(timeout);
    }
  }

  // 阶段的输出部分：在完成条件判断之后调用，所以转入动作改变归属后，本周期的滚筒状态随之更新。
  private void writeStageOutputs() {
    // 回到 Idle 且手臂已到下方区域或远离 reef 时，解除净空钳制。
    if (reefClampActive && SelectionState.isIdleState(state)) {
      boolean armInDownRegion = Math.abs(MathUtil.angleModulus(arm.positionRad())) < Math.PI / 2;
      if (armInDownRegion || liveReef.atSafeReefDistance()) {
        reefClampActive = false;
      }
    }
    // reef 得分链进入时没能锁定侧：定位和联盟恢复后锁定，并按新目标重新计时。
    if (isCoralL2L3L4Scoring(state) && !reefSideLocked && tryLockReefSide()) {
      resolveStageTarget();
    }

    // 每周期重新计算有效目标和实际滚筒状态。
    StageTargets targets = resolveCurrentTargets();
    EffectiveGoals effective = computeEffectiveGoals(measuredSnapshot(), targets);
    currentEff = effective;
    RollerState actualArm;
    Intake.RollerState actualIntake;
    if (localizationWaitActive()) {
      actualArm = RollerState.OFF;
      actualIntake = Intake.RollerState.OFF;
    } else {
      actualArm = actualArmRoller(targets);
      actualIntake = targets.intakeRoller();
    }
    writeOutputs(targets, effective, actualArm, actualIntake);
  }

  // 故障当周期零输出，并保留 reef 上下文和启动待机，恢复后按原计划安全回收。
  private void handleFault(FaultReason reason) {
    faulted = true;
    faultLatched = true;
    faultReason = reason;
    state = SystemState.FAULT_LATCHED;
    waitSnapshot = null;
    activeHoldKey = ActionKey.NONE;
    material.enterPhase();
    stopOutputs();
  }

  // 根图整体被取消（禁用、切换模式或被抢占）：进入停止状态，下一次构图从停止状态开始。
  private void stopAll() {
    faulted = false;
    faultLatched = true;
    faultReason = FaultReason.NONE;
    state = SystemState.FAULT_LATCHED;
    waitSnapshot = null;
    activeHoldKey = ActionKey.NONE;
    material.enterPhase();
    sideChangePhase = SideChangePhase.CURRENT_SAFE;
    selection.resetToIdle();
    stopOutputs();
  }

  // ===== 根图使用的查询与转入动作 =====

  SelectionState selection() {
    return selection;
  }

  /** 进入本状态时记录的动作键。 */
  ActionKey activeHoldKey() {
    return activeHoldKey;
  }

  Arm arm() {
    return arm;
  }

  Intake intake() {
    return intake;
  }

  /** 动作键是否按住；NONE 视为恒按住，CARRIED 指进入本状态时沿用的那个键。 */
  boolean held(ActionKey key) {
    return switch (key) {
      case RT -> controls.rt();
      case A -> controls.a();
      case Y -> controls.y();
      case LT -> controls.lt();
      case RB -> controls.rb();
      case CARRIED -> held(activeHoldKey);
      case NONE -> true;
    };
  }

  /** 本周期的到位结果：三轴在阶段目标的容差内并稳定持续 0.15 秒。 */
  boolean ready() {
    return currentReady;
  }

  /** 动作键仍按住且已到位：动作链沿动作键推进的条件。 */
  boolean heldAndReady(ActionKey key) {
    return held(key) && currentReady;
  }

  /** intake 有料且观测有效。 */
  boolean intakeHasCoralConfirmed() {
    return intake.hasCoral() && intakeObservationValid();
  }

  /** 手臂有料且观测有效。 */
  boolean armTookPiece() {
    return arm.hasObject() && armObservationValid();
  }

  /** 本周期是否检测到故障；根图据此转入停止状态。 */
  boolean faulted() {
    return faulted;
  }

  /** arm 观测有效：上一周期实际 roller 在送料。 */
  boolean armObservationValid() {
    return arm.connected() && lastActualArmRoller.isFeeding();
  }

  /** intake 观测有效：上一周期实际 roller 在送料。 */
  boolean intakeObservationValid() {
    return intake.connected() && lastActualIntakeRoller.isFeeding();
  }

  /** arm 清空确认：连续低电流、无料，且不是 25A 卡料。 */
  boolean clearingConfirmedArm() {
    return material.clearingConfirmedArm(
        currentNow, armObservationValid(), arm.rollerStatorCurrentAmps(), arm.hasObject());
  }

  /** intake L1 清空确认：有效观测下 linebreak 显示无料。 */
  boolean clearingConfirmedIntake() {
    return material.clearingConfirmedIntake(
        lastActualIntakeRoller, intakeObservationValid(), intake.hasCoral());
  }

  /** L2、L3 得分的放置距离门：已退到安全放置距离。 */
  boolean atSafePlacementDistance() {
    return liveReef.atSafePlacementDistance();
  }

  void holdPiece(HeldPiece piece) {
    selection.setHeldPiece(piece);
  }

  void releasePiece() {
    selection.clearHeldPiece();
  }

  void resetMaterialFeed() {
    material.resetFeed();
  }

  /** 清空确认后清除归属并结束送料计时。 */
  void releasePieceWhenCleared() {
    if (clearingConfirmedArm()) {
      releasePiece();
      resetMaterialFeed();
    }
  }

  /** B 取消键是否按下。 */
  boolean cancelPressed() {
    return controls.b();
  }

  /** Back 切侧键是否按下。 */
  boolean sideChangePressed() {
    return controls.back();
  }

  // Idle 类状态的完成条件：当周期提交排队的请求；提交后归属或模式对应的 Idle 状态变了，就结束并转到那个状态。
  boolean idleOutdated() {
    selection.commitPendingSelection();
    return selection.idleForHeldPiece() != state;
  }

  // SIDE_CHANGE 每周期：到位后推进一个子阶段，新侧收好到位后结束。
  boolean sideChangeStep() {
    if (!currentReady) {
      return false;
    }
    if (sideChangePhase == SideChangePhase.CURRENT_SAFE) {
      sideChangePhase = SideChangePhase.UP;
      resolveStageTarget();
      return false;
    }
    if (sideChangePhase == SideChangePhase.UP) {
      // 抬到竖直时提交新侧。
      SuperstructureState.ArmSide newSide;
      if (selection.side() == SuperstructureState.ArmSide.LEFT) {
        newSide = SuperstructureState.ArmSide.RIGHT;
      } else {
        newSide = SuperstructureState.ArmSide.LEFT;
      }
      selection.commitSide(newSide);
      sideChangePhase = SideChangePhase.NEW_SAFE;
      resolveStageTarget();
      return false;
    }
    sideChangePhase = SideChangePhase.CURRENT_SAFE;
    return true;
  }

  // ===== 阶段目标 =====

  // 阶段进入时一次：锁定阶段终点。forward 表按最终 intake 姿态选，arm 角在连续分支上取最近等价角。
  private void resolveStageTarget() {
    StageTargets targets = resolveCurrentTargets();
    ReefSide reefSide = lockedReefSide;
    if (!isCoralL2L3L4Scoring(state)) {
      reefSide = ReefSide.NEITHER;
    }
    stageTarget =
        StageTargetResolver.resolveStageTarget(
            targets.elevatorMeters(),
            targets.armPivot(),
            selection.side().toArmSide(),
            arm.positionRad(),
            targets.intakePivot(),
            reefSide);
    stageTiming.enterPhase(currentNow);
    material.enterPhase();
  }

  // reef 感知的得分链进入时锁定 reef 侧。定位或联盟无效、自动侧无法判定时返回 false，保持等待。
  private boolean tryLockReefSide() {
    if (!isCoralL2L3L4Scoring(state)) {
      reefSideLocked = false;
      lockedReefSide = ReefSide.NEITHER;
      return true;
    }
    if (reefSideLocked) {
      return true;
    }
    ReefContext reef = computeReefContext();
    if (!reef.localizationValid() || !reef.allianceKnown()) {
      return false;
    }
    boolean hasOverride = selection.consumeManualSideOverride();
    if (!hasOverride) {
      if (reef.sideCloserToReef() == ReefSide.NEITHER) {
        return false;
      }
      autoSelectSideFromReef(reef);
    }
    if (hasOverride) {
      lockedReefSide = armSideToReefSide(selection.side());
    } else {
      lockedReefSide = reef.sideCloserToReef();
    }
    reefSideLocked = true;
    reefClampActive = true;
    return true;
  }

  private StageTargets resolveCurrentTargets() {
    // 启动待机：首次使能且无机构动作时 arm 保持 UP。
    if (startupIdle && state == SystemState.CORAL_IDLE) {
      return StageTargets.of(
          ElevatorConfig.DOWN,
          Arm.PivotState.UP,
          RollerState.IDLE,
          PivotState.UP,
          Intake.RollerState.OFF);
    }
    if (state == SystemState.SIDE_CHANGE) {
      return sideChangeTargets();
    }
    return SuperstructureState.resolveTargets(
        state, selection.coralLevel(), selection.algaePickupHeight());
  }

  // SIDE_CHANGE 的目标：抬到竖直之前收在当前侧，之后收在新侧。
  private StageTargets sideChangeTargets() {
    Arm.PivotState pivot;
    if (sideChangePhase == SideChangePhase.UP) {
      pivot = Arm.PivotState.UP;
    } else {
      pivot = Arm.PivotState.SAFE_INSIDE_ROBOT_ANGLE;
    }
    return StageTargets.of(
        ElevatorConfig.PRE_HANDOFF, pivot, RollerState.OFF, PivotState.UP, Intake.RollerState.OFF);
  }

  // 实际 arm roller：PLACE 到点后才启用；AFTER 持料时立即出料不等回收；已清空时 OFF。
  private RollerState actualArmRoller(StageTargets targets) {
    boolean coralScoring =
        state == SystemState.CORAL_PLACE_SCORE || state == SystemState.CORAL_AFTER_SCORE;
    if (coralScoring && selection.heldPiece() != HeldPiece.CORAL_ARM) {
      return RollerState.OFF;
    }
    if (state == SystemState.CORAL_AFTER_SCORE) {
      return targets.armRoller();
    }
    boolean gatedByReady =
        state == SystemState.CORAL_PLACE_SCORE
            || state == SystemState.ALGAE_SCORE_BARGE
            || state == SystemState.ALGAE_SCORE_PROCESSOR;
    if (gatedByReady && !currentReady) {
      return RollerState.OFF;
    }
    return targets.armRoller();
  }

  private MeasuredSnapshot measuredSnapshot() {
    return new MeasuredSnapshot(
        elevator.positionMeters(),
        arm.positionRad(),
        arm.velocityRadS(),
        intake.positionRad(),
        intake.velocityRadS());
  }

  // 本周期有效目标：定位等待时用入口快照，否则按实测做车内约束和 reef 净空限制。
  private EffectiveGoals computeEffectiveGoals(MeasuredSnapshot measured, StageTargets targets) {
    if (localizationWaitActive()) {
      if (waitSnapshot == null) {
        // 等待开始时存一次入口快照。
        waitSnapshot =
            new EffectiveGoals(measured.elevatorMeters(), measured.armRad(), measured.intakeRad());
      }
      return waitSnapshot;
    }
    waitSnapshot = null;
    return MotionConstrainer.constrainMotion(
        stageTarget, measured, targets.intakePivot().angleRad(), liveReef, reefClampActive);
  }

  private void writeOutputs(
      StageTargets targets,
      EffectiveGoals effective,
      RollerState actualArm,
      Intake.RollerState actualIntake) {
    elevator.applyGoal(effective.elevatorMeters());
    arm.applyGoal(targets.armPivot(), effective.armRad(), actualArm);
    intake.applyGoal(targets.intakePivot(), effective.intakeRad(), actualIntake);
    lastActualArmRoller = actualArm;
    lastActualIntakeRoller = actualIntake;
    recordOutputs(actualArm, actualIntake);
  }

  // 三机构零输出，滚筒按 OFF 记录。
  private void stopOutputs() {
    elevator.handleDisabled();
    arm.handleDisabled();
    intake.handleDisabled();
    lastActualArmRoller = RollerState.OFF;
    lastActualIntakeRoller = Intake.RollerState.OFF;
    recordOutputs(RollerState.OFF, Intake.RollerState.OFF);
  }

  // ===== 输出与故障判定 =====

  private FaultReason checkTimeouts() {
    if (material.materialTimedOut(currentNow)) {
      return FaultReason.MATERIAL_TIMEOUT;
    }
    // 运动超时按真正到期的机构给出原因；受限暂停的机构不累计可运动时间。
    StageTiming.MotionTimeoutMechanism timedOut =
        stageTiming.motionTimeoutMechanism(elevator, arm, intake, stageTarget, state);
    return switch (timedOut) {
      case ELEVATOR -> FaultReason.MOTION_TIMEOUT_ELEVATOR;
      case ARM -> FaultReason.MOTION_TIMEOUT_ARM;
      case INTAKE -> FaultReason.MOTION_TIMEOUT_INTAKE;
      case NONE -> FaultReason.NONE;
    };
  }

  private boolean anyActionKeyHeld() {
    return controls.lt() || controls.rb() || controls.rt() || controls.a() || controls.y();
  }

  private boolean anyRequestKey() {
    return anyActionKeyHeld() || controls.b() || controls.x() || controls.back();
  }

  // Idle、取消、切侧和停止不算机构动作，不清除启动待机。
  private static boolean isNonActionState(SystemState state) {
    return SelectionState.isIdleState(state)
        || state == SystemState.CANCEL
        || state == SystemState.SIDE_CHANGE
        || state == SystemState.FAULT_LATCHED;
  }

  // ===== reef 感知 =====

  private ReefContext computeReefContext() {
    return ReefStrategy.compute(
        poseSupplier.get(),
        reefCenterSupplier.get(),
        allianceKnownSupplier.getAsBoolean(),
        preciseSupplier.getAsBoolean());
  }

  // Coral L2、L3、L4 得分链：PREPARE → START → PLACE → AFTER。
  private boolean isCoralL2L3L4Scoring(SystemState state) {
    if (selection.coralLevel() == CoralLevel.L1) {
      return false;
    }
    return state == SystemState.CORAL_PREPARE_SCORE
        || state == SystemState.CORAL_START_SCORE
        || state == SystemState.CORAL_PLACE_SCORE
        || state == SystemState.CORAL_AFTER_SCORE;
  }

  // 定位等待：reef 得分链中定位或联盟失效、侧尚未锁定时冻结三机构；钳制生效期间的安全回收只在定位失效时冻结。
  private boolean localizationWaitActive() {
    if (isCoralL2L3L4Scoring(state)) {
      if (!reefSideLocked) {
        return true;
      }
      return !liveReef.localizationValid() || !liveReef.allianceKnown();
    }
    if (reefClampActive) {
      return !liveReef.localizationValid() || !liveReef.allianceKnown();
    }
    return false;
  }

  // arm 被 reef 净空实际钳制（目标被改变）时算受限。
  private boolean armReefHeldByClamp() {
    double reefClamped =
        ReefStrategy.clampReefProximity(
            stageTarget.armRad(), arm.positionRad(), liveReef, reefClampActive);
    return Math.abs(reefClamped - stageTarget.armRad()) > 1e-9;
  }

  // 按 reef 近侧自动选 arm side。
  private void autoSelectSideFromReef(ReefContext reef) {
    if (reef.sideCloserToReef() == ReefSide.RIGHT) {
      selection.setSideAuto(SuperstructureState.ArmSide.RIGHT);
    } else if (reef.sideCloserToReef() == ReefSide.LEFT) {
      selection.setSideAuto(SuperstructureState.ArmSide.LEFT);
    }
  }

  // 手动覆盖锁定时把 arm side 映射到 reef 侧。
  private static ReefSide armSideToReefSide(SuperstructureState.ArmSide armSide) {
    if (armSide == SuperstructureState.ArmSide.RIGHT) {
      return ReefSide.RIGHT;
    }
    return ReefSide.LEFT;
  }

  // ===== 日志 =====

  private void recordOutputs(RollerState actualArm, Intake.RollerState actualIntake) {
    Logger.recordOutput("Superstructure/SystemState", state.name());
    Logger.recordOutput("Superstructure/Mode", selection.mode().name());
    Logger.recordOutput("Superstructure/Side", selection.side().name());
    Logger.recordOutput("Superstructure/CoralLevel", selection.coralLevel().name());
    Logger.recordOutput("Superstructure/AlgaePickupHeight", selection.algaePickupHeight().name());
    Logger.recordOutput("Superstructure/AlgaeScoreTarget", selection.algaeScoreTarget().name());
    Logger.recordOutput("Superstructure/HeldPiece", selection.heldPiece().name());
    Logger.recordOutput("Superstructure/HasObject", arm.hasObject());
    Logger.recordOutput("Superstructure/HasCoral", intake.hasCoral());
    Logger.recordOutput("Superstructure/FaultLatched", faultLatched);
    Logger.recordOutput("Superstructure/FaultReason", faultReason.name());
    Logger.recordOutput("Superstructure/ActiveHoldKey", activeHoldKey.name());
    Logger.recordOutput("Superstructure/ArmObservationValid", armObservationValid());
    Logger.recordOutput("Superstructure/IntakeObservationValid", intakeObservationValid());
    Logger.recordOutput("Superstructure/ActualArmRoller", actualArm.name());
    Logger.recordOutput("Superstructure/ActualIntakeRoller", actualIntake.name());
    Logger.recordOutput("Superstructure/StageTarget/ElevatorMeters", stageTarget.elevatorMeters());
    Logger.recordOutput("Superstructure/StageTarget/ArmRad", stageTarget.armRad());
    Logger.recordOutput("Superstructure/StageTarget/IntakeRad", stageTarget.intakeRad());
    Logger.recordOutput("Superstructure/MaterialFeedSinceSec", material.materialFeedSinceSec());
    Logger.recordOutput("Superstructure/ClearSinceSec", material.clearSinceSec());
    Logger.recordOutput("Superstructure/ActionCompleted", selection.isActionCompleted());
    Logger.recordOutput("Superstructure/Reef/SideCloserToReef", liveReef.sideCloserToReef().name());
    Logger.recordOutput("Superstructure/Reef/AtSafeReefDistance", liveReef.atSafeReefDistance());
    Logger.recordOutput(
        "Superstructure/Reef/AtSafePlacementDistance", liveReef.atSafePlacementDistance());
    Logger.recordOutput("Superstructure/Reef/LocalizationValid", liveReef.localizationValid());
    Logger.recordOutput("Superstructure/Reef/AllianceKnown", liveReef.allianceKnown());
    Logger.recordOutput("Superstructure/Reef/LockedReefSide", lockedReefSide.name());
    Logger.recordOutput("Superstructure/Reef/ManualSideOverride", selection.manualSideOverride());
    Logger.recordOutput("Superstructure/Reef/ReefClampActive", reefClampActive);
    Logger.recordOutput("Superstructure/Reef/StartupIdle", startupIdle);
    Logger.recordOutput("Superstructure/Reef/WaitingReason", reefWaitingReason());
  }

  // 放置距离和侧的等待原因，供日志诊断。
  private String reefWaitingReason() {
    // 非得分状态：钳制生效的安全回收期间，实际被 reef 钳制时显示净空等待。
    if (!isCoralL2L3L4Scoring(state)) {
      if (reefClampActive && armReefHeldByClamp()) {
        return "ReefClearance";
      }
      return "None";
    }
    if (!liveReef.localizationValid()) {
      return "LocalizationInvalid";
    }
    if (!liveReef.allianceKnown()) {
      return "AllianceUnknown";
    }
    if (!reefSideLocked) {
      return "SideIndeterminate";
    }
    // L2、L3 的放置距离门未达；L4 没有这道门。
    boolean waitingPlacementDistance =
        state == SystemState.CORAL_PLACE_SCORE
            && selection.coralLevel() != CoralLevel.L4
            && !liveReef.atSafePlacementDistance();
    if (waitingPlacementDistance) {
      return "PlacementDistance";
    }
    return "None";
  }

  // ===== 访问器：测试、仿真物料模型与日志观测用 =====

  public SystemState state() {
    return state;
  }

  SuperstructureState.Mode mode() {
    return selection.mode();
  }

  SuperstructureState.ArmSide side() {
    return selection.side();
  }

  CoralLevel coralLevel() {
    return selection.coralLevel();
  }

  SuperstructureState.AlgaePickupHeight algaePickupHeight() {
    return selection.algaePickupHeight();
  }

  SuperstructureState.AlgaeScoreTarget algaeScoreTarget() {
    return selection.algaeScoreTarget();
  }

  /** 当前物料归属；道具可视化据此决定显示哪些道具。 */
  public HeldPiece heldPiece() {
    return selection.heldPiece();
  }

  boolean faultLatched() {
    return faultLatched;
  }

  FaultReason faultReason() {
    return faultReason;
  }

  boolean isActionCompleted() {
    return selection.isActionCompleted();
  }

  /** 当前锁定的阶段目标。 */
  StageTarget stageTarget() {
    return stageTarget;
  }

  boolean reefClampActive() {
    return reefClampActive;
  }

  boolean startupIdle() {
    return startupIdle;
  }

  ReefSide lockedReefSide() {
    return lockedReefSide;
  }

  /** 本周期应用的有效目标。 */
  EffectiveGoals currentEffective() {
    return currentEff;
  }
}
