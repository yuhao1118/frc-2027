// 纯协调器：持 Elevator/Arm/Intake 三 Subsystem 引用（非 requirement），做周期流程编排、阶段目标/运动约束输出
// 与故障处理。Coral/Algae 阶段转换拆给 CoralStageMachine/AlgaeStageMachine；选择/计时/物料各归其类。
// update 顺序：建立阶段目标 → 计算到位/物料/超时结果（每周期一次）→ 转换读该结果 → 切阶段后建立新目标与输出。
package frc.robot.subsystems.superstructure;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.Arm.RollerState;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.Intake.PivotState;
import frc.robot.subsystems.superstructure.MotionConstrainer.EffectiveGoals;
import frc.robot.subsystems.superstructure.MotionConstrainer.MeasuredSnapshot;
import frc.robot.subsystems.superstructure.ReefStrategy.ReefContext;
import frc.robot.subsystems.superstructure.ReefStrategy.ReefSide;
import frc.robot.subsystems.superstructure.SuperstructureState.CoralLevel;
import frc.robot.subsystems.superstructure.SuperstructureState.StageTargets;
import frc.robot.subsystems.superstructure.SuperstructureState.SystemState;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.MathUtil;

/** Superstructure 协调器：周期流程 + 阶段目标/约束输出 + 故障处理；实现 StageContext 供阶段机调用。 */
public final class Superstructure implements StageContext {
  private final Elevator elevator;
  private final Arm arm;
  private final Intake intake;
  private final DoubleSupplier clock;
  private final Supplier<Pose2d> poseSupplier;
  private final BooleanSupplier allianceKnownSupplier;
  private final BooleanSupplier preciseSupplier;
  private final Supplier<Translation2d> reefCenterSupplier;
  private final SelectionState selection = new SelectionState();
  private final StageTiming stageTiming = new StageTiming();
  private final MaterialConfirmation material = new MaterialConfirmation();
  private final CoralStageMachine coralMachine = new CoralStageMachine();
  private final AlgaeStageMachine algaeMachine = new AlgaeStageMachine();

  // SIDE_CHANGE 子阶段：当前侧 safe → 最近 Up → 提交新侧 → 新侧 safe → Idle。
  private enum SideChangePhase {
    CURRENT_SAFE,
    UP,
    NEW_SAFE
  }

  private SideChangePhase sideChangePhase = SideChangePhase.CURRENT_SAFE;

  private SystemState state = SystemState.CORAL_IDLE;
  private SystemState prevState = null; // null 强制初始 Idle 配对。
  private StageTargetResolver.StageTarget stageTarget =
      new StageTargetResolver.StageTarget(ElevatorConfig.DOWN, Math.PI, 0.0);
  private boolean forceResolve = true;

  // 启动待机：首次使能且尚未执行机构动作时 arm 保持 UP（与仿真初始 π 一致）。第一次有效机构动作后清除。
  private boolean startupIdle = true;

  private boolean faultLatched;
  private FaultReason faultReason = FaultReason.NONE;

  // reef 感知：动作链锁定的 reef 侧（首次 reef-aware 进入时锁定，非 reef-aware 重置）。
  private boolean reefSideLocked;
  private ReefSide lockedReefSide = ReefSide.NEITHER;
  // reef 净空钳制激活：Coral L2–L4 得分链及其安全回收期间 true，其他状态 false。
  private boolean reefClampActive;
  // 本周期 live reef 上下文（净空钳制与放置距离门用）。
  private ReefContext liveReef = ReefContext.invalid();

  // 定位等待入口快照：等待开始存一次、结束清除；等待期间 effective 始终用它，不追随实测。
  private EffectiveGoals waitSnapshot;
  // 本周期应用的 effective 目标（测试观测用）。
  private EffectiveGoals currentEff;

  // 当前动作身份（阶段机读它判 PRE_TRANSFER/HANDOFF 的释放）。
  private ActionKey activeHoldKey = ActionKey.NONE;

  // 上一周期实际 roller（ObservationValid 与清空样本用）。
  private RollerState lastActualArmRoller = RollerState.OFF;
  private Intake.RollerState lastActualIntakeRoller = Intake.RollerState.OFF;

  // 本周期缓存（StageContext 暴露给阶段机）。
  private SuperstructureInputs currentInputs = SuperstructureInputs.empty();
  private double currentNow;
  private boolean currentReady;

  /** 故障具体原因（运动/物料/断连/禁用），日志与诊断用。 */
  public enum FaultReason {
    NONE,
    DISABLED,
    MECHANISM_DISCONNECT,
    MOTION_TIMEOUT_ELEVATOR,
    MOTION_TIMEOUT_ARM,
    MOTION_TIMEOUT_INTAKE,
    MATERIAL_TIMEOUT
  }

  public Superstructure(
      Elevator elevator,
      Arm arm,
      Intake intake,
      DoubleSupplier clock,
      Supplier<Pose2d> poseSupplier,
      BooleanSupplier allianceKnownSupplier,
      BooleanSupplier preciseSupplier,
      Supplier<Translation2d> reefCenterSupplier) {
    this.elevator = elevator;
    this.arm = arm;
    this.intake = intake;
    this.clock = clock;
    this.poseSupplier = poseSupplier;
    this.allianceKnownSupplier = allianceKnownSupplier;
    this.preciseSupplier = preciseSupplier;
    this.reefCenterSupplier = reefCenterSupplier;
  }

  /** 每周期由 TeleopSuperstructureCommand.execute 调用。 */
  public void update(SuperstructureInputs inputs) {
    double now = clock.getAsDouble();
    this.currentInputs = inputs;
    this.currentNow = now;
    // 每周期计算 live reef 上下文（净空钳制与放置距离门用）。
    this.liveReef = computeReefContext();

    // 1. 禁用/断连 → FAULT_LATCHED 当周期零输出。
    if (!inputs.enabled() || !inputs.connected()) {
      enterFault(FaultReason.DISABLED);
      handleDisabledOutput();
      return;
    }
    if (!elevator.connected() || !arm.connected() || !intake.connected()) {
      enterFault(FaultReason.MECHANISM_DISCONNECT);
      handleDisabledOutput();
      return;
    }

    // 2. FAULT 恢复：键全松+enabled+connected 只清 faultLatched，等新请求才恢复。
    if (faultLatched || state == SystemState.FAULT_LATCHED) {
      if (SelectionState.allKeysReleased(inputs) && inputs.enabled() && inputs.connected()) {
        faultLatched = false;
        selection.clearActionCompletedIfKeysReleased(inputs);
      }
      if (faultLatched || state == SystemState.FAULT_LATCHED) {
        if (SelectionState.anyRequest(inputs) && !faultLatched) {
          // 新请求触发恢复到 Idle，本周期只配对 Idle 目标并输出。
          transitionTo(selection.idleForHeldPiece(), ActionKey.NONE, now);
          resolveStageTargetIfNeeded(now);
          outputIdleNow();
        } else {
          handleDisabledOutput();
        }
        return;
      }
    }

    // 3. Dpad 选择：Idle 立即改并重建阶段目标；动作中选不同目标→排队 pending + CANCEL（安全回收），相同选择不触发。
    SelectionState.DpadResult dpadResult =
        selection.handleDpad(inputs, SelectionState.isIdleState(state));
    if (dpadResult == SelectionState.DpadResult.IDLE_CHANGED) {
      forceResolve = true;
    } else if (dpadResult == SelectionState.DpadResult.PENDING_CANCEL
        && state != SystemState.CANCEL) {
      // 动作中选不同目标：停止送料、安全回收；到点提交 pending；旧动作键全松后接受新请求。
      transitionTo(SystemState.CANCEL, ActionKey.NONE, now);
    }

    // 4. 建立当前阶段目标（若上一周期转换或 Idle 改选）。
    resolveStageTargetIfNeeded(now);

    // 5. 计算本周期到位结果（每周期一次，转换读该结果）。
    boolean ready = stageTiming.stageReady(elevator, arm, intake, stageTarget, now);
    // 定位/联盟无效或侧未锁定时不算就绪（hold 等待，防过早转换）。
    if (localizationWaitActive()) {
      ready = false;
    }
    this.currentReady = ready;

    // 6. 更新物料计时与清空样本（用上一周期实际 roller + 当前原始电流）。
    material.update(
        now,
        lastActualArmRoller,
        lastActualIntakeRoller,
        armObservationValid(),
        arm.rollerStatorCurrentAmps());

    // 物料清空确认后结束送料计时，防止跨阶段/等待净空时误超时（25A 真卡料不清空不豁免）。
    if (clearingConfirmedArm()) {
      material.resetFeed();
    }

    // 7. 计算 pre-transition effective（供 held 判定）→ 累计可运动时间 → 超时 → FAULT 当周期零输出。
    StageTargets targetsForHold = resolveCurrentTargets();
    MeasuredSnapshot measuredForHold = measuredSnapshot();
    EffectiveGoals effForHold = computeEffectiveGoals(measuredForHold, targetsForHold);
    boolean wait = localizationWaitActive();
    boolean armReefHeld = armReefHeldByClamp();
    boolean armHeld = wait || armReefHeld;
    // arm 被 reef 钳制且电梯 effective 被车内约束抬高于 stage 目标时，电梯也无法到位 → 暂停电梯计时。
    boolean elevatorHeld =
        wait
            || (armReefHeld
                && Math.abs(effForHold.elevatorMeters() - stageTarget.elevatorMeters()) > 1e-9);
    stageTiming.tick(now, elevatorHeld, armHeld, wait);
    // 定位 hold 期间送料 OFF 并重置送料计时，避免跨等待误超时。
    if (wait) {
      material.resetFeed();
    }
    FaultReason timeout = checkTimeouts(now);
    if (timeout != FaultReason.NONE) {
      enterFault(timeout);
      handleDisabledOutput();
      return;
    }

    // 8. 边沿请求（B/X/Back）。
    SystemState stateBefore = state;
    handleEdgeRequests(inputs, now);

    // 9. 状态推进（CANCEL/SIDE_CHANGE 在协调器；其余派发到阶段机）。
    if (state == stateBefore) {
      handleStateTransitions(inputs, now, ready);
    }

    // 10. 若转换发生，建立新阶段目标；新阶段刚进入不算就绪。
    if (state != stateBefore) {
      resolveStageTargetIfNeeded(now);
      currentReady = false;
    }

    // 11. reef 净空钳制释放：回到 Idle 且 arm 已到 DOWN 区或已远离 reef 时关闭。
    //     保留到安全回收完成或明确已远离，避免 Idle.DOWN 穿 reef。
    if (reefClampActive && SelectionState.isIdleState(state)) {
      boolean armInDownRegion = Math.abs(MathUtil.angleModulus(arm.positionRad())) < Math.PI / 2;
      if (armInDownRegion || liveReef.atSafeReefDistance()) {
        reefClampActive = false;
      }
    }

    // 12. reef-aware 但尚未锁定侧时，定位/联盟恢复则重新触发阶段目标解析（手动覆盖或自动侧可判定即锁定）。
    if (isCoralL2L3L4Scoring(state) && !reefSideLocked) {
      ReefContext reef = computeReefContext();
      if (reef.localizationValid() && reef.allianceKnown()) {
        forceResolve = true;
        resolveStageTargetIfNeeded(now);
      }
    }

    // 13. 输出（每周期 post-transition 重新计算 effective + control）。
    StageTargets targets = resolveCurrentTargets();
    EffectiveGoals eff = computeEffectiveGoals(measuredSnapshot(), targets);
    currentEff = eff;
    RollerState actualArm;
    Intake.RollerState actualIntake;
    if (wait) {
      actualArm = RollerState.OFF;
      actualIntake = Intake.RollerState.OFF;
    } else {
      actualArm = actualArmRoller(targets, currentReady);
      actualIntake = actualIntakeRoller(targets);
    }
    writeEffectiveAndControl(targets, eff, actualArm, actualIntake);
    lastActualArmRoller = actualArm;
    lastActualIntakeRoller = actualIntake;
  }

  // ===== 状态转换 =====

  // 边沿请求：B 取消、X 切 mode（Idle 立即提交，动作中走 pending→CANCEL→提交）、Back 切侧（SIDE_CHANGE）。
  private void handleEdgeRequests(SuperstructureInputs inputs, double now) {
    if (inputs.bRising()) {
      transitionTo(SystemState.CANCEL, ActionKey.NONE, now);
      return;
    }
    if (inputs.xRising()) {
      selection.requestModeToggle(SelectionState.isIdleState(state));
      if (!SelectionState.isIdleState(state)) {
        transitionTo(SystemState.CANCEL, ActionKey.NONE, now);
      } else {
        transitionTo(selection.idleForHeldPiece(), ActionKey.NONE, now);
      }
      return;
    }
    if (inputs.backRising()) {
      sideChangePhase = SideChangePhase.CURRENT_SAFE;
      transitionTo(SystemState.SIDE_CHANGE, ActionKey.NONE, now);
    }
  }

  // 状态推进：CANCEL/SIDE_CHANGE 在协调器；CORAL_* / ALGAE_* 派发到阶段机。
  private void handleStateTransitions(SuperstructureInputs inputs, double now, boolean ready) {
    if (state == SystemState.CANCEL) {
      if (ready) {
        selection.commitPendingMode();
        selection.commitPendingSelection();
        selection.markActionCompleted();
        transitionTo(selection.idleForHeldPiece(), ActionKey.NONE, now);
      }
      return;
    }
    if (state == SystemState.SIDE_CHANGE) {
      handleSideChangeProgress(now);
      return;
    }
    if (isCoralState(state)) {
      coralMachine.step(this);
    } else if (isAlgaeState(state)) {
      algaeMachine.step(this);
    }
  }

  private static boolean isCoralState(SystemState state) {
    return state.name().startsWith("CORAL_");
  }

  private static boolean isAlgaeState(SystemState state) {
    return state.name().startsWith("ALGAE_");
  }

  // SIDE_CHANGE 子阶段：当前侧 safe → Up → 提交新侧 → 新侧 safe → Idle。
  private void handleSideChangeProgress(double now) {
    if (!currentReady) {
      return;
    }
    switch (sideChangePhase) {
      case CURRENT_SAFE -> {
        sideChangePhase = SideChangePhase.UP;
        forceResolve = true;
      }
      case UP -> {
        // 在 Up（π）处提交新侧。
        SuperstructureState.ArmSide newSide;
        if (selection.side() == SuperstructureState.ArmSide.LEFT) {
          newSide = SuperstructureState.ArmSide.RIGHT;
        } else {
          newSide = SuperstructureState.ArmSide.LEFT;
        }
        selection.commitSide(newSide);
        sideChangePhase = SideChangePhase.NEW_SAFE;
        forceResolve = true;
      }
      case NEW_SAFE -> {
        sideChangePhase = SideChangePhase.CURRENT_SAFE;
        selection.markActionCompleted();
        transitionTo(selection.idleForHeldPiece(), ActionKey.NONE, now);
      }
    }
  }

  // ===== 输出与控制 =====

  // 阶段进入时一次：resolve stageTarget + enterPhase + writeRequested。
  private void resolveStageTargetIfNeeded(double now) {
    if (state != prevState || forceResolve) {
      // reef 感知：首次 reef-aware 进入时锁定 reefSide，非 reef-aware 重置。
      boolean reefAware = isCoralL2L3L4Scoring(state);
      ReefSide reefSideForResolve;
      if (reefAware) {
        if (!reefSideLocked) {
          ReefContext reef = computeReefContext();
          // 定位/联盟无效时保持机构等待，不锁定。
          if (!reef.localizationValid() || !reef.allianceKnown()) {
            // 保持当前 stageTarget（hold），不解析新目标，等定位恢复。
            prevState = state;
            forceResolve = false;
            return;
          }
          // 侧可判定：手动覆盖消费一次用该侧锁定；无覆盖才要求自动侧可判定（非 NEITHER）。
          boolean hasOverride = selection.consumeManualSideOverride();
          if (!hasOverride) {
            if (reef.sideCloserToReef() == ReefSide.NEITHER) {
              // 自动侧不可判定：保持等待。
              prevState = state;
              forceResolve = false;
              return;
            }
            autoSelectSideFromReef(reef);
          }
          ReefSide resolvedReefSide;
          if (hasOverride) {
            resolvedReefSide = armSideToReefSide(selection.side());
          } else {
            resolvedReefSide = reef.sideCloserToReef();
          }
          lockedReefSide = resolvedReefSide;
          reefSideLocked = true;
          reefClampActive = true;
        }
        reefSideForResolve = lockedReefSide;
      } else {
        reefSideLocked = false;
        lockedReefSide = ReefSide.NEITHER;
        reefSideForResolve = ReefSide.NEITHER;
      }

      StageTargets targets = resolveCurrentTargets();
      stageTarget =
          StageTargetResolver.resolveStageTarget(
              targets.elevatorMeters(),
              targets.armPivot(),
              selection.side().toArmSide(),
              arm.positionRad(),
              targets.intakePivot(),
              reefSideForResolve);
      stageTiming.enterPhase(now);
      material.enterPhase();
      elevator.setRequestedGoal(targets.elevatorMeters());
      arm.setRequestedPivot(targets.armPivot(), selection.side().toArmSide());
      intake.setRequestedPivot(targets.intakePivot());
      prevState = state;
      forceResolve = false;
    }
  }

  // 三机构实测快照。
  private MeasuredSnapshot measuredSnapshot() {
    return new MeasuredSnapshot(
        elevator.positionMeters(),
        arm.positionRad(),
        arm.velocityRadS(),
        intake.positionRad(),
        intake.velocityRadS());
  }

  // 本周期 effective：定位等待时用入口快照（冻结三轴实测，不追随），否则用 MotionConstrainer 结果。
  private EffectiveGoals computeEffectiveGoals(MeasuredSnapshot measured, StageTargets targets) {
    if (localizationWaitActive()) {
      if (waitSnapshot == null) {
        // 入口快照：等待开始存一次。
        waitSnapshot =
            new EffectiveGoals(measured.elevatorMeters(), measured.armRad(), measured.intakeRad());
      }
      return waitSnapshot;
    }
    waitSnapshot = null;
    return MotionConstrainer.constrainMotion(
        stageTarget, measured, targets.intakePivot().angleRad(), liveReef, reefClampActive);
  }

  // 每周期：写 effective + updateControl。eff 由调用方预先计算（定位等待时为入口快照）。
  private void writeEffectiveAndControl(
      StageTargets targets,
      EffectiveGoals eff,
      RollerState actualArm,
      Intake.RollerState actualIntake) {
    elevator.setEffectiveGoal(eff.elevatorMeters());
    arm.setEffectivePivotRad(eff.armRad());
    intake.setEffectivePivotRad(eff.intakeRad());

    arm.setRequestedRoller(actualArm);
    intake.setRequestedRoller(actualIntake);
    elevator.updateControl();
    arm.updateControl();
    intake.updateControl();

    recordOutputs(targets, actualArm, actualIntake);
  }

  // FAULT 恢复时本周期输出 Idle 目标（零 roller）。
  private void outputIdleNow() {
    StageTargets idleTargets = resolveCurrentTargets();
    EffectiveGoals eff = computeEffectiveGoals(measuredSnapshot(), idleTargets);
    currentEff = eff;
    RollerState idleArm = actualArmRoller(idleTargets, false);
    Intake.RollerState idleIntake = actualIntakeRoller(idleTargets);
    writeEffectiveAndControl(idleTargets, eff, idleArm, idleIntake);
    lastActualArmRoller = idleArm;
    lastActualIntakeRoller = idleIntake;
  }

  private StageTargets resolveCurrentTargets() {
    // 启动待机：首次使能且无机构动作时 arm 保持 UP（Elevator.DOWN + Arm.UP + Intake.UP）。
    if (startupIdle && state == SystemState.CORAL_IDLE) {
      return StageTargets.of(
          ElevatorConfig.DOWN,
          Arm.PivotState.UP,
          Arm.RollerState.IDLE,
          Intake.PivotState.UP,
          Intake.RollerState.OFF);
    }
    if (state == SystemState.SIDE_CHANGE) {
      return sideChangeTargets();
    }
    return SuperstructureState.resolveTargets(
        state, selection.coralLevel(), selection.algaePickupHeight());
  }

  // SIDE_CHANGE 子阶段目标：当前侧 safe → Up → 新侧 safe。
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
  private RollerState actualArmRoller(StageTargets targets, boolean ready) {
    // Coral 得分链：已清空时滚筒 OFF，结束送料计时，避免重复吐料/超时。
    if ((state == SystemState.CORAL_PLACE_SCORE || state == SystemState.CORAL_AFTER_SCORE)
        && selection.heldPiece() != HeldPiece.CORAL_ARM) {
      return RollerState.OFF;
    }
    // Coral AFTER：下压已完成，持料时立即出料，不等回收到位。
    if (state == SystemState.CORAL_AFTER_SCORE) {
      return targets.armRoller();
    }
    // PLACE/Algae 得分：到点后才启用滚轮。
    if (state == SystemState.CORAL_PLACE_SCORE
        || state == SystemState.ALGAE_SCORE_BARGE
        || state == SystemState.ALGAE_SCORE_PROCESSOR) {
      if (!ready) {
        return RollerState.OFF;
      }
    }
    return targets.armRoller();
  }

  // 实际 intake roller：不 gated（In/Out 立即启用）。
  private Intake.RollerState actualIntakeRoller(StageTargets targets) {
    return targets.intakeRoller();
  }

  // ===== StageContext 实现 =====

  @Override
  public SuperstructureInputs inputs() {
    return currentInputs;
  }

  @Override
  public double now() {
    return currentNow;
  }

  @Override
  public SystemState state() {
    return state;
  }

  @Override
  public boolean ready() {
    return currentReady;
  }

  @Override
  public SelectionState selection() {
    return selection;
  }

  @Override
  public Elevator elevator() {
    return elevator;
  }

  @Override
  public Arm arm() {
    return arm;
  }

  @Override
  public Intake intake() {
    return intake;
  }

  @Override
  public ActionKey currentHoldKey() {
    return activeHoldKey;
  }

  @Override
  public boolean armObservationValid() {
    // 须核查上一周期实际送料模式：Off 后旧 Debouncer 真 / IDLE 保持电流不算新摄入确认。
    return arm.connected() && lastActualArmRoller.isFeeding();
  }

  @Override
  public boolean intakeObservationValid() {
    // 须核查上一周期实际送料模式：Off 后旧 Debouncer 真 / IDLE 保持电流不算新摄入确认。
    return intake.connected() && lastActualIntakeRoller.isFeeding();
  }

  @Override
  public boolean clearingConfirmedArm() {
    return material.clearingConfirmedArm(
        currentNow, armObservationValid(), arm.rollerStatorCurrentAmps(), arm.hasObject());
  }

  @Override
  public boolean clearingConfirmedIntake() {
    return material.clearingConfirmedIntake(
        lastActualIntakeRoller, intakeObservationValid(), intake.hasCoral());
  }

  @Override
  public boolean atSafePlacementDistance() {
    return liveReef.atSafePlacementDistance();
  }

  @Override
  public void enter(SystemState next, ActionKey holdKey) {
    transitionTo(next, holdKey, currentNow);
  }

  @Override
  public void enterIdle() {
    // 安全回收到按归属的 Idle：提交 pending 选择，动作身份清 NONE。
    selection.commitPendingSelection();
    transitionTo(selection.idleForHeldPiece(), ActionKey.NONE, currentNow);
  }

  @Override
  public void setHeldPiece(HeldPiece piece) {
    selection.setHeldPiece(piece);
  }

  @Override
  public void clearHeldPiece() {
    selection.clearHeldPiece();
  }

  @Override
  public void markActionCompleted() {
    selection.markActionCompleted();
  }

  @Override
  public void resetMaterialFeed() {
    material.resetFeed();
  }

  // ===== reef 感知 =====

  // 本周期 reef 上下文：从 Localization 位姿 + reef 中心 + 已记录联盟计算。
  private ReefContext computeReefContext() {
    return ReefStrategy.compute(
        poseSupplier.get(),
        reefCenterSupplier.get(),
        allianceKnownSupplier.getAsBoolean(),
        preciseSupplier.getAsBoolean());
  }

  // Coral L2/L3/L4 得分链状态（reef-aware）：PREPARE→START→PLACE→AFTER。
  private boolean isCoralL2L3L4Scoring(SystemState state) {
    if (selection.coralLevel() == CoralLevel.L1) {
      return false;
    }
    return state == SystemState.CORAL_PREPARE_SCORE
        || state == SystemState.CORAL_START_SCORE
        || state == SystemState.CORAL_PLACE_SCORE
        || state == SystemState.CORAL_AFTER_SCORE;
  }

  // 定位等待：reef-aware 得分链中定位/联盟失效或侧尚未锁定时，冻结三机构、送料 OFF、ready=false。
  // 保留旧锁定 plan，恢复后按原计划继续。无关 L1/Algae/普通取料不受影响。
  // reefClampActive 的 CANCEL/Idle 安全回收期间也等待：仅在定位/联盟无效时冻结（非得分状态不要求 reefSideLocked）。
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

  // arm 被 reef 净空实际钳制（目标被改变）时算 held：定位不可信 hold 或过渡区钳制。
  // 近 reef 但目标未被限制时不豁免，坏 arm 仍正常超时。
  private boolean armReefHeldByClamp() {
    double reefClamped =
        ReefStrategy.clampReefProximity(
            stageTarget.armRad(), arm.positionRad(), liveReef, reefClampActive);
    return Math.abs(reefClamped - stageTarget.armRad()) > 1e-9;
  }

  // 按 reef 近侧自动选 arm side：RIGHT→RIGHT, LEFT→LEFT, NEITHER→保持当前。
  private void autoSelectSideFromReef(ReefContext reef) {
    if (reef.sideCloserToReef() == ReefSide.RIGHT) {
      selection.setSideAuto(SuperstructureState.ArmSide.RIGHT);
    } else if (reef.sideCloserToReef() == ReefSide.LEFT) {
      selection.setSideAuto(SuperstructureState.ArmSide.LEFT);
    }
    // NEITHER: 保持当前 side。
  }

  // 手动覆盖锁定时把 arm side 映射到 reef side（分支选择用）。
  private static ReefSide armSideToReefSide(SuperstructureState.ArmSide armSide) {
    if (armSide == SuperstructureState.ArmSide.RIGHT) {
      return ReefSide.RIGHT;
    }
    return ReefSide.LEFT;
  }

  // ===== 物料/运动超时 =====

  private FaultReason checkTimeouts(double now) {
    if (material.materialTimedOut(now)) {
      return FaultReason.MATERIAL_TIMEOUT;
    }
    // 运动超时按各机构真正到期判断（held 期间已在 tick 中暂停），按到期机构给具体原因。
    StageTiming.MotionTimeoutMechanism m =
        stageTiming.motionTimeoutMechanism(elevator, arm, intake, stageTarget, state);
    switch (m) {
      case ELEVATOR -> {
        return FaultReason.MOTION_TIMEOUT_ELEVATOR;
      }
      case ARM -> {
        return FaultReason.MOTION_TIMEOUT_ARM;
      }
      case INTAKE -> {
        return FaultReason.MOTION_TIMEOUT_INTAKE;
      }
      default -> {
        return FaultReason.NONE;
      }
    }
  }

  // ===== 故障 =====

  private void enterFault(FaultReason reason) {
    faultLatched = true;
    faultReason = reason;
    state = SystemState.FAULT_LATCHED;
    prevState = SystemState.FAULT_LATCHED;
    forceResolve = false;
    // 清等待快照供重新捕捉；保留 reefClampActive/reefSideLocked/startupIdle 供恢复后安全回收。
    waitSnapshot = null;
    // 禁用/故障期间保留 reefClampActive 和 reefSideLocked：恢复后仍按原 plan 安全回收。
    activeHoldKey = ActionKey.NONE;
    material.enterPhase();
    lastActualArmRoller = RollerState.OFF;
    lastActualIntakeRoller = Intake.RollerState.OFF;
  }

  /** 禁用信号（外部调用 + update 内部 disabled 路径）：零电压 + FAULT_LATCHED 锁存。 */
  public void handleDisabled() {
    enterFault(FaultReason.DISABLED);
    handleDisabledOutput();
  }

  // 故障/禁用期间维持零输出。
  private void handleDisabledOutput() {
    elevator.handleDisabled();
    arm.handleDisabled();
    intake.handleDisabled();
    lastActualArmRoller = RollerState.OFF;
    lastActualIntakeRoller = Intake.RollerState.OFF;
    recordOutputs(
        SuperstructureState.resolveTargets(
            state, selection.coralLevel(), selection.algaePickupHeight()),
        RollerState.OFF,
        Intake.RollerState.OFF);
  }

  /** 命令 end：各 mechanism.stop + 动作失效/重新武装。保留 reef 上下文与尚未结束的 startup 待恢复后安全回收。 */
  public void stopAll() {
    elevator.handleDisabled();
    arm.handleDisabled();
    intake.handleDisabled();
    // 重新武装 = 进 FAULT_LATCHED，等键全松+enabled+新请求才恢复。
    // 不清 reefClampActive/reefSideLocked/lockedReefSide/startupIdle：恢复后按原 plan 安全回收/保持待机。
    enterFault(FaultReason.NONE);
    sideChangePhase = SideChangePhase.CURRENT_SAFE;
    selection.resetToIdle();
    recordOutputs(
        SuperstructureState.resolveTargets(
            state, selection.coralLevel(), selection.algaePickupHeight()),
        RollerState.OFF,
        Intake.RollerState.OFF);
  }

  // ===== 辅助 =====

  private void transitionTo(SystemState next, ActionKey holdKey, double now) {
    // 第一次有效机构动作（非 Idle/Cancel/SideChange/Fault）后清除启动待机。
    if (startupIdle && !isNonActionState(next)) {
      startupIdle = false;
    }
    state = next;
    activeHoldKey = holdKey;
    // stageTarget/timer 在 resolveStageTargetIfNeeded 阶段进入时重置。
  }

  // Idle/Cancel/SideChange/Fault 是非动作状态（不动 arm 到 DOWN），不清除启动待机。
  private static boolean isNonActionState(SystemState state) {
    return SelectionState.isIdleState(state)
        || state == SystemState.CANCEL
        || state == SystemState.SIDE_CHANGE
        || state == SystemState.FAULT_LATCHED;
  }

  private void recordOutputs(
      StageTargets targets, RollerState actualArm, Intake.RollerState actualIntake) {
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
    // reef 感知日志。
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

  // 放置距离/侧等待原因：供日志诊断。复用实际 held 判断，已锁定后失去定位/联盟同样显示。
  private String reefWaitingReason() {
    // 非得分状态：reefClampActive 安全回收期间实际被 reef 钳制时显示净空等待。
    if (!isCoralL2L3L4Scoring(state)) {
      if (reefClampActive && armReefHeldByClamp()) {
        return "ReefClearance";
      }
      return "None";
    }
    // 得分链：定位/联盟失效（无论是否已锁定）。
    if (!liveReef.localizationValid()) {
      return "LocalizationInvalid";
    }
    if (!liveReef.allianceKnown()) {
      return "AllianceUnknown";
    }
    if (!reefSideLocked) {
      return "SideIndeterminate";
    }
    // L2/L3 PLACE 放置距离门未达；L4 无此门。
    if (state == SystemState.CORAL_PLACE_SCORE
        && selection.coralLevel() != CoralLevel.L4
        && !liveReef.atSafePlacementDistance()) {
      return "PlacementDistance";
    }
    return "None";
  }

  // 访问器（测试与日志用）。state() 由 StageContext 实现提供。
  public SuperstructureState.Mode mode() {
    return selection.mode();
  }

  public SuperstructureState.ArmSide side() {
    return selection.side();
  }

  public SuperstructureState.CoralLevel coralLevel() {
    return selection.coralLevel();
  }

  public SuperstructureState.AlgaePickupHeight algaePickupHeight() {
    return selection.algaePickupHeight();
  }

  public SuperstructureState.AlgaeScoreTarget algaeScoreTarget() {
    return selection.algaeScoreTarget();
  }

  public HeldPiece heldPiece() {
    return selection.heldPiece();
  }

  public boolean faultLatched() {
    return faultLatched;
  }

  public FaultReason faultReason() {
    return faultReason;
  }

  public ActionKey activeHoldKey() {
    return activeHoldKey;
  }

  /** 动作完成标记：true 表示当前动作完成，等所有动作键松开才接受新请求。 */
  public boolean isActionCompleted() {
    return selection.isActionCompleted();
  }

  /** 当前锁定的阶段目标（测试与日志观测用，只读）。 */
  public StageTargetResolver.StageTarget stageTarget() {
    return stageTarget;
  }

  /** reef 净空钳制是否激活（测试观测用）。 */
  public boolean reefClampActive() {
    return reefClampActive;
  }

  /** 启动待机是否仍在（测试观测用）。 */
  public boolean startupIdle() {
    return startupIdle;
  }

  /** 锁定的 reef 侧（测试观测用）。 */
  public ReefSide lockedReefSide() {
    return lockedReefSide;
  }

  /** 本周期应用的 effective 目标（测试观测用）。 */
  EffectiveGoals currentEffective() {
    return currentEff;
  }
}
