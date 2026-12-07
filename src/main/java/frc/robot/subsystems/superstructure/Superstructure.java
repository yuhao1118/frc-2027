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
import frc.robot.subsystems.superstructure.SuperstructureState.StageTargets;
import frc.robot.subsystems.superstructure.SuperstructureState.SystemState;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/** Superstructure 协调器：周期流程 + 阶段目标/约束输出 + 故障处理；实现 StageContext 供阶段机调用。 */
public final class Superstructure implements StageContext {
  private final Elevator elevator;
  private final Arm arm;
  private final Intake intake;
  private final DoubleSupplier clock;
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
      new StageTargetResolver.StageTarget(ElevatorConfig.PRE_HANDOFF, Math.PI, 0.0);
  private boolean forceResolve = true;

  private boolean faultLatched;
  private FaultReason faultReason = FaultReason.NONE;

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

  public Superstructure(Elevator elevator, Arm arm, Intake intake, DoubleSupplier clock) {
    this.elevator = elevator;
    this.arm = arm;
    this.intake = intake;
    this.clock = clock;
  }

  /** 每周期由 TeleopSuperstructureCommand.execute 调用。 */
  public void update(SuperstructureInputs inputs) {
    double now = clock.getAsDouble();
    this.currentInputs = inputs;
    this.currentNow = now;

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
          outputIdleNow(now);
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
    this.currentReady = ready;

    // 6. 更新物料计时与清空样本（用上一周期实际 roller + 当前原始电流）。
    material.update(
        now,
        lastActualArmRoller,
        lastActualIntakeRoller,
        armObservationValid(),
        arm.rollerStatorCurrentAmps());

    // 7. 超时 → FAULT 当周期零输出（运动超时按各机构就绪分别判定；物料超时不含 Descore）。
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

    // 11. 输出（每周期更新 effective + control）。
    StageTargets targets = resolveCurrentTargets();
    RollerState actualArm = actualArmRoller(targets, currentReady);
    Intake.RollerState actualIntake = actualIntakeRoller(targets);
    writeEffectiveAndControl(now, targets, actualArm, actualIntake);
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
      StageTargets targets = resolveCurrentTargets();
      stageTarget =
          StageTargetResolver.resolveStageTarget(
              targets.elevatorMeters(),
              targets.armPivot(),
              selection.side().toArmSide(),
              arm.positionRad(),
              targets.intakePivot());
      stageTiming.enterPhase(now);
      material.enterPhase();
      elevator.setRequestedGoal(targets.elevatorMeters());
      arm.setRequestedPivot(targets.armPivot(), selection.side().toArmSide());
      intake.setRequestedPivot(targets.intakePivot());
      prevState = state;
      forceResolve = false;
    }
  }

  // 每周期：constrainMotion 写 effective + updateControl。
  private void writeEffectiveAndControl(
      double now, StageTargets targets, RollerState actualArm, Intake.RollerState actualIntake) {
    var measured =
        new MotionConstrainer.MeasuredSnapshot(
            elevator.positionMeters(),
            arm.positionRad(),
            arm.velocityRadS(),
            intake.positionRad(),
            intake.velocityRadS());
    var eff =
        MotionConstrainer.constrainMotion(stageTarget, measured, targets.intakePivot().angleRad());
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
  private void outputIdleNow(double now) {
    StageTargets idleTargets = resolveCurrentTargets();
    RollerState idleArm = actualArmRoller(idleTargets, false);
    Intake.RollerState idleIntake = actualIntakeRoller(idleTargets);
    writeEffectiveAndControl(now, idleTargets, idleArm, idleIntake);
    lastActualArmRoller = idleArm;
    lastActualIntakeRoller = idleIntake;
  }

  private StageTargets resolveCurrentTargets() {
    if (state == SystemState.SIDE_CHANGE) {
      return sideChangeTargets();
    }
    return SuperstructureState.resolveTargets(
        state, selection.coralLevel(), selection.algaePickupHeight());
  }

  // SIDE_CHANGE 子阶段目标：当前侧 safe → Up → 新侧 safe。
  private StageTargets sideChangeTargets() {
    Arm.PivotState pivot =
        sideChangePhase == SideChangePhase.UP
            ? Arm.PivotState.UP
            : Arm.PivotState.SAFE_INSIDE_ROBOT_ANGLE;
    return StageTargets.of(
        ElevatorConfig.PRE_HANDOFF, pivot, RollerState.OFF, PivotState.UP, Intake.RollerState.OFF);
  }

  // 实际 arm roller：PLACE_SCORE/AFTER_SCORE/ALGAE_SCORE_* 到点后才启用 Out/SlowOut。
  private RollerState actualArmRoller(StageTargets targets, boolean ready) {
    if (state == SystemState.CORAL_PLACE_SCORE
        || state == SystemState.CORAL_AFTER_SCORE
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

  // ===== 物料/运动超时 =====

  private FaultReason checkTimeouts(double now) {
    if (material.materialTimedOut(now)) {
      return FaultReason.MATERIAL_TIMEOUT;
    }
    if (stageTiming.checkMotionTimeout(elevator, arm, intake, stageTarget, now, state)) {
      // 按未就绪机构给具体原因。
      if (!stageTiming.elevatorReady(elevator, stageTarget)) {
        return FaultReason.MOTION_TIMEOUT_ELEVATOR;
      }
      if (!stageTiming.armReady(arm, stageTarget)) {
        return FaultReason.MOTION_TIMEOUT_ARM;
      }
      return FaultReason.MOTION_TIMEOUT_INTAKE;
    }
    return FaultReason.NONE;
  }

  // ===== 故障 =====

  private void enterFault(FaultReason reason) {
    faultLatched = true;
    faultReason = reason;
    state = SystemState.FAULT_LATCHED;
    prevState = SystemState.FAULT_LATCHED;
    forceResolve = false;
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

  /** 命令 end：各 mechanism.stop + 动作失效/重新武装。传感器事实（HeldPiece）不清零。 */
  public void stopAll() {
    elevator.handleDisabled();
    arm.handleDisabled();
    intake.handleDisabled();
    // 重新武装 = 进 FAULT_LATCHED，等键全松+enabled+新请求才恢复。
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
    state = next;
    activeHoldKey = holdKey;
    // stageTarget/timer 在 resolveStageTargetIfNeeded 阶段进入时重置。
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
}
