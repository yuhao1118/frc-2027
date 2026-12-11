// 上层流程的根图宿主：持有机构、手柄和赛题上下文，提供状态命令的模板、停止和取消两个状态、全局转移、请求入口和日志。
// 它不认识具体的业务状态：每个状态的目标、完成条件和转移由流程文件登记；reef 和切换手臂侧这类跨状态的条件，
// 也由流程登记后对全部状态生效。
// 每个状态命令的顺序固定：读到位与物料 → 计时并检查超时 → 判断完成条件 → 写三个机构的目标。
package frc.robot.superstructure;

import frc.robot.controls.DriverControls;
import frc.robot.field.ReefGeometry.ReefSide;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.Arm.RollerState;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.Intake.PivotState;
import frc.robot.superstructure.GameContext.Dpad;
import frc.robot.superstructure.GameContext.HeldPiece;
import frc.robot.superstructure.MechanismKinematics.EffectiveGoals;
import frc.robot.superstructure.MechanismKinematics.MeasuredSnapshot;
import frc.robot.superstructure.MechanismKinematics.StageTarget;
import frc.robot.superstructure.SuperstructureState.StageTargets;
import frc.robot.superstructure.SuperstructureState.SystemState;
import java.util.EnumMap;
import java.util.Map;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.DoubleUnaryOperator;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * 上层流程的根图宿主：长期存在，持有依赖和上下文；每次 OpMode.start 调一次 buildRootGraph 得到新的根图。
 *
 * <p>流程通过两类方法使用宿主：登记（{@link #stage} 和它后面的一组登记方法），以及查询当前周期的结果（到位、动作键、故障）。
 */
public final class Superstructure {
  /** 状态在流程里的角色，决定宿主类对它的通用处理。 */
  public enum StageKind {
    /** 等待请求：不检查运动超时；上一个状态以完成方式进入时，把上一个动作记为完成。 */
    IDLE,
    /** 机构动作：第一次进入动作状态时清除启动待机。 */
    ACTION,
    /** 在安全姿态之间过渡，例如取消：不算机构动作，运动超时照常检查。 */
    SAFE
  }

  /** 当前动作的启动键：根图用它判断保持和释放，同一动作链的多个状态共用一个键。 */
  public enum ActionKey {
    /** 不看动作键：等待请求的状态和过渡状态没有保持要求。 */
    NONE,
    /** 沿用上一个状态的动作键：转运链的中间状态可能由不同的键进入。 */
    CARRIED,
    RT,
    A,
    Y,
    LT,
    RB
  }

  /** 故障具体原因（运动、物料、断连），日志与诊断用。 */
  public enum FaultReason {
    NONE,
    DISABLED,
    MECHANISM_DISCONNECT,
    MOTION_TIMEOUT_ELEVATOR,
    MOTION_TIMEOUT_ARM,
    MOTION_TIMEOUT_INTAKE,
    MATERIAL_TIMEOUT
  }

  /** 登记状态的返回值：流程用它追加该状态自己的目标来源。 */
  final class Stage {
    private final SystemState state;

    private Stage(SystemState state) {
      this.state = state;
    }

    /** 这个状态的目标不用状态表里的，改由下面的来源给出，例如随子阶段变化的切换手臂侧目标。 */
    Stage targetsFrom(Supplier<StageTargets> targets) {
      targetSources.put(state, targets);
      return this;
    }
  }

  private final Elevator elevator;
  private final Arm arm;
  private final Intake intake;
  private final DriverControls controls;
  private final DoubleSupplier clock;
  private final BooleanSupplier teleopSupplier;
  private final GameContext game = new GameContext();
  // 流程对象长期存在：reef 侧的锁定这类状态要跨一次动作的多个状态保存。
  private final CoralGraph coral;
  private final AlgaeGraph algae;

  // 流程登记的状态。
  private final Map<SystemState, State> states = new EnumMap<>(SystemState.class);
  private final Map<SystemState, StageKind> kinds = new EnumMap<>(SystemState.class);
  private final Map<SystemState, Supplier<StageTargets>> targetSources =
      new EnumMap<>(SystemState.class);

  // 流程登记的条件，每次构图时重新登记。默认值不产生任何影响。
  private Supplier<Boolean> stageEnter = () -> true;
  private Runnable beforeOutputs = () -> {};
  private BooleanSupplier freezeCondition = () -> false;
  private DoubleUnaryOperator armLimit = DoubleUnaryOperator.identity();
  private Supplier<ReefSide> reefSide = () -> ReefSide.NEITHER;
  private Runnable extraRecorder = () -> {};

  private SystemState state = SystemState.FAULT_LATCHED;
  // 上电后还没有进入任何状态时的目标：电梯在底、手臂朝上、intake 收起。
  private StageTarget stageTarget =
      new StageTarget(
          SuperstructureConstants.DOWN, Arm.PivotState.UP.rawAngleRad(), PivotState.UP.angleRad());
  // 这一步的数值目标是否已经定下。reef 得分链可能因定位不足暂时定不下来，这时保持上一个目标。
  private boolean targetLocked;
  // 上一次构图之前是否从未运行过根图：首次遥控使能从等待请求的状态开始。
  private boolean neverRan = true;

  // 启动待机：首次使能且尚未执行机构动作时手臂保持朝上。第一次进入动作状态后清除。
  private boolean startupIdle = true;

  private boolean faultLatched;
  // 本周期检测到故障：根图据此从任何状态转入停止状态。
  private boolean faulted;
  private FaultReason faultReason = FaultReason.NONE;

  // 定位等待入口快照：等待开始时存一次、结束时清除；等待期间的有效目标始终用它，不追随实测。
  private EffectiveGoals waitSnapshot;
  // 本周期应用的有效目标（测试观测用）。
  private EffectiveGoals currentEffective;

  // 当前动作身份：动作键，用于释放判定与日志。
  private ActionKey activeHoldKey = ActionKey.NONE;

  // 周期序号：每个状态命令的测量周期加一。流程用它区分本周期和上一周期的结果。
  private long cycle;

  // 本周期的到位结果。
  private boolean currentReady;

  // 状态之间的两个交接标记。
  // settled：进入状态后的第一个周期为假，按键转移因此不会在进入的那个周期触发。
  private boolean settled;
  // completedExit：上一个状态的命令以完成方式结束；以完成方式进入等待请求的状态即视为动作完成。
  private boolean completedExit;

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
    this.teleopSupplier = teleopSupplier;
    this.coral =
        new CoralGraph(
            this, poseSupplier, allianceKnownSupplier, preciseSupplier, reefCenterSupplier);
    this.algae = new AlgaeGraph(this);
  }

  // ===== 请求：只排队，由根图消费 =====

  /** X 请求：切换模式，保留持料归属。等待请求的状态当周期提交，动作中先安全回收再提交。 */
  public void requestModeToggle() {
    game.requestModeToggle();
  }

  /** 方向键请求：按当前模式选择档位或目标。 */
  public void requestDpad(Dpad direction) {
    game.requestDpad(direction);
  }

  // ===== 根图 =====

  /** OpMode.start 调一次：构造新的根图。首次遥控使能从等待请求的状态开始；自动模式，或上一次根图被取消后，从停止状态开始。 */
  public Command buildRootGraph() {
    states.clear();
    kinds.clear();
    targetSources.clear();
    stageEnter = () -> true;
    beforeOutputs = () -> {};
    freezeCondition = () -> false;
    armLimit = DoubleUnaryOperator.identity();
    reefSide = () -> ReefSide.NEITHER;
    extraRecorder = () -> {};

    StateMachine machine = new StateMachine("Superstructure");
    State stopped = machine.addState(stoppedCommand());
    states.put(SystemState.FAULT_LATCHED, stopped);
    // 取消：收回到车内安全姿态，到位即结束；排队的请求随下一个状态提交。
    stage(machine, SystemState.CANCEL, StageKind.SAFE, ActionKey.NONE, this::ready);
    coral.addStates(machine);
    algae.addStates(machine);

    boolean firstGraph = neverRan;
    neverRan = false;
    machine.setInitialState(states.get(startingState(firstGraph)));
    // 全局转移先声明：同一周期内多条转移同时成立时，先声明的生效。
    declareGlobalTransitions(machine);
    coral.declareTransitions(machine);
    algae.declareTransitions();
    declareRecoveryTransitions(machine);

    // 外层只等待状态机；根图整体被取消时三机构零输出。状态之间交接不停输出。
    return Command.noRequirements(coroutine -> coroutine.await(machine))
        .whenCanceled(this::stopAll)
        .named("SuperstructureRoot");
  }

  // 首次遥控使能从等待请求的状态开始；自动模式或上一次根图被取消后，从停止状态开始。
  private SystemState startingState(boolean firstGraph) {
    if (firstGraph && teleopSupplier.getAsBoolean()) {
      return game.idleState();
    }
    return SystemState.FAULT_LATCHED;
  }

  // 故障、B 取消、X 与方向键请求三条转移从任何状态出发，所以先于流程的转移声明。
  private void declareGlobalTransitions(StateMachine machine) {
    State stopped = states.get(SystemState.FAULT_LATCHED);
    State cancel = states.get(SystemState.CANCEL);

    // 故障：手柄或机构断连、运动或物料超时。
    machine.switchFromAny(allExcept()).to(stopped).when(this::faulted);

    // B 取消。取消状态本身不重复触发。
    machine
        .switchFromAny(allExcept(SystemState.CANCEL))
        .to(cancel)
        .when(onKey(this::cancelPressed));

    // X 与方向键请求：动作中先安全回收，回收完成时提交；等待请求的状态在自己的命令里当周期提交。
    machine.switchFromAny(actionStates()).to(cancel).when(onKey(game::hasPendingSelection));
  }

  // 取消状态和停止状态完成后都回到按归属选出的等待状态。
  private void declareRecoveryTransitions(StateMachine machine) {
    states.get(SystemState.CANCEL).switchTo(idleState()).whenComplete();
    states.get(SystemState.FAULT_LATCHED).switchTo(idleState()).whenComplete();
  }

  /** 登记一个状态：命令占用三个机构，每周期先测量、再判断完成条件、最后写目标。离开只靠流程声明的转移。 */
  Stage stage(
      StateMachine machine,
      SystemState state,
      StageKind kind,
      ActionKey key,
      BooleanSupplier completes) {
    kinds.put(state, kind);
    states.put(state, machine.addState(stageCommand(state, key, completes)));
    return new Stage(state);
  }

  // ===== 流程登记：对全部状态生效的条件 =====

  /** 登记进入状态时的动作，每个状态进入时调用一次。返回 false 表示这一步的目标暂时定不下来：宿主保持上一个目标，并在之后的每个周期重试。 */
  void onStageEnter(Supplier<Boolean> action) {
    stageEnter = action;
  }

  /** 登记每周期写目标之前的动作，例如解除已经安全的手臂限制。 */
  void beforeOutputs(Runnable action) {
    beforeOutputs = action;
  }

  /** 登记等待条件：成立时三个机构保持当前位置、滚筒停止、不算到位，可运动时间不累计。 */
  void freezeWhile(BooleanSupplier condition) {
    freezeCondition = condition;
  }

  /** 登记对手臂目标的限制：每周期在运动学解算之前改写手臂的目标。目标因此改变时，手臂算被限制。 */
  void limitArmBy(DoubleUnaryOperator limit) {
    armLimit = limit;
  }

  /** 登记这一步锁定目标时使用的 reef 侧，用来选手臂的转动方向。 */
  void reefSideFor(Supplier<ReefSide> side) {
    reefSide = side;
  }

  /** 登记写日志时的附加记录：流程在这里记录自己的诊断字段。 */
  void recordExtras(Runnable recorder) {
    extraRecorder = recorder;
  }

  // ===== 状态命令的固定顺序 =====

  private Command stageCommand(SystemState state, ActionKey key, BooleanSupplier completes) {
    return Command.requiring(elevator, arm, intake)
        .executing(
            coroutine -> {
              enterStage(state, key);
              while (true) {
                measureStage();
                if (faulted) {
                  // 故障当周期已零输出；停在这里，根图随即转入停止状态。
                  coroutine.park();
                } else {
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

  // 停止状态：三机构零输出。遥控使能、动作键全部松开过并出现新请求后回到等待状态；自动模式停在这里。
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

  private void enterStage(SystemState next, ActionKey key) {
    state = next;
    if (key != ActionKey.CARRIED) {
      activeHoldKey = key;
    }
    if (startupIdle && kinds.get(next) == StageKind.ACTION) {
      startupIdle = false;
    }
    // 以完成方式进入等待请求的状态即动作完成：等所有动作键松开才接受新请求。
    boolean byCompletion = completedExit;
    completedExit = false;
    if (byCompletion && kinds.get(next) == StageKind.IDLE) {
      game.markActionCompleted();
    }
    faulted = false;
    settled = false;
    targetLocked = stageEnter.get();
    if (targetLocked) {
      lockStageTarget();
    }
  }

  // 测量部分：到位、物料计时、可运动时间、超时检查。检测到故障时置 faulted 并零输出。
  private void measureStage() {
    cycle++;
    if (!controls.connected()) {
      handleFault(FaultReason.DISABLED);
      return;
    }
    if (!elevator.connected() || !arm.connected() || !intake.connected()) {
      handleFault(FaultReason.MECHANISM_DISCONNECT);
      return;
    }
    game.clearActionCompletedIfKeysReleased(anyActionKeyHeld());

    // 到位：三个机构都停在各自的目标上。等待期间不算到位。
    // 三个查询每周期都要调用：稳定时间只在调用时推进，所以先各自取值，不用 && 的短路写法。
    boolean elevatorSettled = elevator.atTarget(stageTarget.elevatorMeters());
    boolean armSettled = arm.atTarget(stageTarget.armRad());
    boolean intakeSettled = intake.atTarget(stageTarget.intakeRad());
    currentReady = elevatorSettled && armSettled && intakeSettled;
    boolean wait = freezeCondition.getAsBoolean();
    if (wait) {
      currentReady = false;
    }

    // 物料计时：送料计时与清空计时。
    arm.tickMaterial();
    intake.tickMaterial();

    // 可运动时间：被限制住的机构不累计。手臂的目标被限制时手臂受限；
    // 电梯的有效目标因此被抬高、到不了这一步的目标时，电梯同样受限。
    double limitedArmRad = armLimit.applyAsDouble(stageTarget.armRad());
    boolean armLimited = Math.abs(limitedArmRad - stageTarget.armRad()) > 1e-9;
    boolean elevatorHeld = wait;
    if (!wait && armLimited) {
      EffectiveGoals goals = effectiveGoals(resolveCurrentTargets(), false, limitedArmRad);
      elevatorHeld = Math.abs(goals.elevatorMeters() - stageTarget.elevatorMeters()) > 1e-9;
    }
    elevator.tickMotion(elevatorHeld);
    arm.tickMotion(wait || armLimited);
    intake.tickMotion(wait);
    // 等待期间不送料，也不累计送料时间。
    if (wait) {
      arm.resetFeedTimer();
      intake.resetFeedTimer();
    }

    FaultReason timeout = checkTimeouts();
    if (timeout != FaultReason.NONE) {
      handleFault(timeout);
    }
  }

  private FaultReason checkTimeouts() {
    if (arm.feedTimedOut() || intake.feedTimedOut()) {
      return FaultReason.MATERIAL_TIMEOUT;
    }
    // 等待请求的状态保持姿态，不是运动，不检查运动超时。
    if (kinds.get(state) == StageKind.IDLE) {
      return FaultReason.NONE;
    }
    // 运动超时按真正到期的机构给出原因。
    if (elevator.motionTimedOut(stageTarget.elevatorMeters())) {
      return FaultReason.MOTION_TIMEOUT_ELEVATOR;
    }
    if (arm.motionTimedOut(stageTarget.armRad())) {
      return FaultReason.MOTION_TIMEOUT_ARM;
    }
    if (intake.motionTimedOut(stageTarget.intakeRad())) {
      return FaultReason.MOTION_TIMEOUT_INTAKE;
    }
    return FaultReason.NONE;
  }

  // 输出部分：在完成条件判断之后调用，所以转入动作改变归属后，本周期的滚筒状态随之更新。
  private void writeStageOutputs() {
    beforeOutputs.run();
    // 进入时没能定下目标的状态，条件满足后在这里定下，并按新目标重新计时。
    if (!targetLocked && stageEnter.get()) {
      lockStageTarget();
    }

    StageTargets targets = resolveCurrentTargets();
    boolean wait = freezeCondition.getAsBoolean();
    double limitedArmRad = armLimit.applyAsDouble(stageTarget.armRad());
    EffectiveGoals effective = effectiveGoals(targets, wait, limitedArmRad);
    currentEffective = effective;

    RollerState actualArm;
    Intake.RollerState actualIntake;
    if (wait) {
      // 等待期间不送料。
      actualArm = RollerState.OFF;
      actualIntake = Intake.RollerState.OFF;
    } else {
      actualArm = actualArmRoller(targets);
      actualIntake = targets.intakeRoller();
    }
    elevator.applyGoal(effective.elevatorMeters());
    arm.applyGoal(targets.armPivot(), effective.armRad(), actualArm);
    intake.applyGoal(targets.intakePivot(), effective.intakeRad(), actualIntake);
    recordOutputs(actualArm, actualIntake);
  }

  // 实际手臂滚筒按状态表的出料时机决定。
  private RollerState actualArmRoller(StageTargets targets) {
    boolean holdingCoral = game.heldPiece() == HeldPiece.CORAL_ARM;
    boolean feeds =
        switch (SuperstructureState.feedTiming(state)) {
          case ALWAYS -> true;
          case WHEN_HOLDING_CORAL -> holdingCoral;
          case WHEN_READY -> currentReady;
          case WHEN_READY_AND_HOLDING_CORAL -> currentReady && holdingCoral;
        };
    if (!feeds) {
      return RollerState.OFF;
    }
    return targets.armRoller();
  }

  // 故障当周期零输出，并保留启动待机，恢复后按原计划安全回收。
  private void handleFault(FaultReason reason) {
    faulted = true;
    faultLatched = true;
    faultReason = reason;
    state = SystemState.FAULT_LATCHED;
    waitSnapshot = null;
    activeHoldKey = ActionKey.NONE;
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
    game.resetToIdle();
    stopOutputs();
  }

  // 与迁移前的故障恢复一致：键全松才解除锁存，锁存解除后新请求触发恢复。
  private boolean recoveryRequested() {
    game.clearActionCompletedIfKeysReleased(anyActionKeyHeld());
    boolean anyRequest = anyRequestKey();
    if (!anyRequest) {
      faultLatched = false;
    }
    // 停止状态不响应 X 和方向键。
    game.discardPendingSelection();
    return teleopSupplier.getAsBoolean() && !faultLatched && anyRequest;
  }

  // ===== 这一步的目标 =====

  // 锁定这一步的数值目标：状态表给出请求，运动学算出数值；同时把三个机构的计时清零。
  private void lockStageTarget() {
    targetLocked = true;
    StageTargets targets = resolveCurrentTargets();
    stageTarget =
        MechanismKinematics.resolveStageTarget(
            targets.elevatorMeters(),
            targets.armPivot(),
            game.side().toArmSide(),
            arm.positionRad(),
            targets.intakePivot(),
            reefSide.get());
    elevator.startMotion();
    arm.startMotion();
    intake.startMotion();
  }

  /** 流程改变了当前状态的目标时调用：按新的目标重新锁定并重新计时。 */
  void relockStageTarget() {
    lockStageTarget();
  }

  // 一个状态的目标：默认来自状态表，登记了目标来源的状态用流程给出的。
  private StageTargets resolveCurrentTargets() {
    Supplier<StageTargets> source = targetSources.get(state);
    if (source == null) {
      return SuperstructureState.targets(state, game);
    }
    return source.get();
  }

  private MeasuredSnapshot measuredSnapshot() {
    return new MeasuredSnapshot(
        elevator.positionMeters(),
        arm.positionRad(),
        arm.velocityRadS(),
        intake.positionRad(),
        intake.velocityRadS());
  }

  // 本周期有效目标：等待时用入口快照，否则把限制后的手臂目标交给运动学，按实测位置解算。
  private EffectiveGoals effectiveGoals(StageTargets targets, boolean wait, double limitedArmRad) {
    if (wait) {
      if (waitSnapshot == null) {
        // 等待开始时存一次入口快照。
        MeasuredSnapshot measured = measuredSnapshot();
        waitSnapshot =
            new EffectiveGoals(measured.elevatorMeters(), measured.armRad(), measured.intakeRad());
      }
      return waitSnapshot;
    }
    waitSnapshot = null;
    StageTarget limitedTarget =
        new StageTarget(stageTarget.elevatorMeters(), limitedArmRad, stageTarget.intakeRad());
    return MechanismKinematics.constrainMotion(
        limitedTarget, measuredSnapshot(), targets.intakePivot().angleRad());
  }

  private void stopOutputs() {
    elevator.handleDisabled();
    arm.handleDisabled();
    intake.handleDisabled();
    recordOutputs(RollerState.OFF, Intake.RollerState.OFF);
  }

  // ===== 流程使用的节点与查询 =====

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

  // 动作状态的节点：除取消和等待请求的状态以外的全部节点。
  private State[] actionStates() {
    return states.keySet().stream()
        .filter(id -> id != SystemState.FAULT_LATCHED && id != SystemState.CANCEL)
        .filter(id -> kinds.get(id) != StageKind.IDLE)
        .map(states::get)
        .toArray(State[]::new);
  }

  // 按归属和当前模式选出的等待状态，在转移发生时才读取。
  Supplier<State> idleState() {
    return () -> states.get(game.idleState());
  }

  /** 当前状态是否在等待请求。 */
  boolean waitingForRequest() {
    return kinds.get(state) == StageKind.IDLE;
  }

  /** 按键转移的条件：进入状态后的第一个周期恒为假，之后才读取条件。 */
  BooleanSupplier onKey(BooleanSupplier condition) {
    return () -> settled && condition.getAsBoolean();
  }

  /** 动作键松开。 */
  BooleanSupplier keyReleased(ActionKey key) {
    return onKey(() -> !held(key));
  }

  /** 等待请求的状态接受新请求的条件：动作完成标记已清除。 */
  BooleanSupplier request(BooleanSupplier condition) {
    return onKey(() -> !game.isActionCompleted() && condition.getAsBoolean());
  }

  GameContext game() {
    return game;
  }

  /** 当前周期序号：流程据此让每个周期只算一次的结果保持到下一周期。 */
  long cycle() {
    return cycle;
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

  /** 本周期的到位结果：三个机构都停在目标上并稳定持续了一段时间。 */
  boolean ready() {
    return currentReady;
  }

  /** 动作键仍按住且已到位：动作链沿动作键推进的条件。 */
  boolean heldAndReady(ActionKey key) {
    return held(key) && currentReady;
  }

  /** 本周期是否检测到故障；根图据此转入停止状态。 */
  boolean faulted() {
    return faulted;
  }

  /** 确认物料归属，并结束送料计时。 */
  void confirmPiece(HeldPiece piece) {
    game.setHeldPiece(piece);
    arm.resetFeedTimer();
    intake.resetFeedTimer();
  }

  /** 清除持料归属。 */
  void releasePiece() {
    game.clearHeldPiece();
  }

  /** 手臂确认物料已经离开时，清除持料归属。 */
  void releasePieceWhenCleared() {
    if (arm.pieceCleared()) {
      game.clearHeldPiece();
    }
  }

  /** B 取消键是否按下。 */
  boolean cancelPressed() {
    return controls.b();
  }

  /** Back 键是否按下。 */
  boolean backPressed() {
    return controls.back();
  }

  // 等待请求的状态的完成条件：当周期提交排队的请求；提交后归属或模式对应的等待状态变了，就结束并转到那个状态。
  boolean idleOutdated() {
    game.commitPendingSelection();
    return game.idleState() != state;
  }

  private boolean anyActionKeyHeld() {
    return controls.lt() || controls.rb() || controls.rt() || controls.a() || controls.y();
  }

  private boolean anyRequestKey() {
    return anyActionKeyHeld() || controls.b() || controls.x() || controls.back();
  }

  // ===== 日志 =====

  // 送料计时起点：手臂和 intake 各自计时，取两者里最早开始送料的一个；都没有在送料时为 NaN。
  private double materialFeedSinceSec() {
    double armFeedSinceSec = arm.feedSinceSec();
    double intakeFeedSinceSec = intake.feedSinceSec();
    if (Double.isNaN(armFeedSinceSec)) {
      return intakeFeedSinceSec;
    }
    if (Double.isNaN(intakeFeedSinceSec)) {
      return armFeedSinceSec;
    }
    return Math.min(armFeedSinceSec, intakeFeedSinceSec);
  }

  private void recordOutputs(RollerState actualArm, Intake.RollerState actualIntake) {
    Logger.recordOutput("Superstructure/SystemState", state.name());
    Logger.recordOutput("Superstructure/Mode", game.mode().name());
    Logger.recordOutput("Superstructure/Side", game.side().name());
    Logger.recordOutput("Superstructure/CoralLevel", game.coralLevel().name());
    Logger.recordOutput("Superstructure/AlgaePickupHeight", game.algaePickupHeight().name());
    Logger.recordOutput("Superstructure/AlgaeScoreTarget", game.algaeScoreTarget().name());
    Logger.recordOutput("Superstructure/HeldPiece", game.heldPiece().name());
    Logger.recordOutput("Superstructure/HasObject", arm.hasObject());
    Logger.recordOutput("Superstructure/HasCoral", intake.hasCoral());
    Logger.recordOutput("Superstructure/FaultLatched", faultLatched);
    Logger.recordOutput("Superstructure/FaultReason", faultReason.name());
    Logger.recordOutput("Superstructure/ActiveHoldKey", activeHoldKey.name());
    Logger.recordOutput("Superstructure/ArmObservationValid", arm.observationValid());
    Logger.recordOutput("Superstructure/IntakeObservationValid", intake.observationValid());
    Logger.recordOutput("Superstructure/ActualArmRoller", actualArm.name());
    Logger.recordOutput("Superstructure/ActualIntakeRoller", actualIntake.name());
    Logger.recordOutput("Superstructure/StageTarget/ElevatorMeters", stageTarget.elevatorMeters());
    Logger.recordOutput("Superstructure/StageTarget/ArmRad", stageTarget.armRad());
    Logger.recordOutput("Superstructure/StageTarget/IntakeRad", stageTarget.intakeRad());
    Logger.recordOutput("Superstructure/MaterialFeedSinceSec", materialFeedSinceSec());
    Logger.recordOutput("Superstructure/ClearSinceSec", arm.clearSinceSec());
    Logger.recordOutput("Superstructure/ActionCompleted", game.isActionCompleted());
    Logger.recordOutput("Superstructure/Reef/StartupIdle", startupIdle);
    extraRecorder.run();
  }

  // ===== 访问器：测试、仿真物料模型与日志观测用 =====

  public SystemState state() {
    return state;
  }

  /** 当前物料归属；道具可视化据此决定显示哪些道具。 */
  public HeldPiece heldPiece() {
    return game.heldPiece();
  }

  GameContext.Mode mode() {
    return game.mode();
  }

  GameContext.ArmSide side() {
    return game.side();
  }

  GameContext.CoralLevel coralLevel() {
    return game.coralLevel();
  }

  GameContext.AlgaePickupHeight algaePickupHeight() {
    return game.algaePickupHeight();
  }

  GameContext.AlgaeScoreTarget algaeScoreTarget() {
    return game.algaeScoreTarget();
  }

  boolean faultLatched() {
    return faultLatched;
  }

  FaultReason faultReason() {
    return faultReason;
  }

  boolean isActionCompleted() {
    return game.isActionCompleted();
  }

  /** 当前锁定的这一步的目标。 */
  StageTarget stageTarget() {
    return stageTarget;
  }

  /** Coral 流程里净空限制是否生效。 */
  boolean reefClampActive() {
    return coral.reefClampActive();
  }

  boolean startupIdle() {
    return startupIdle;
  }

  /** 这一步锁定目标时使用的 reef 侧；不在 reef 得分链里时为 NEITHER。 */
  ReefSide lockedReefSide() {
    return reefSide.get();
  }

  /** 本周期应用的有效目标。 */
  EffectiveGoals currentEffective() {
    return currentEffective;
  }
}
