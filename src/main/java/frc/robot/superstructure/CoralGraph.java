// Coral 模式的流程：登记 Coral 的 14 个状态和切换手臂侧，每个状态的转移与完成条件写在一起。
// reef 侧的锁定、手臂的净空限制和定位等待是本流程里跨状态的条件，登记给宿主类后对全部状态生效。
package frc.robot.superstructure;

import frc.robot.field.ReefGeometry;
import frc.robot.field.ReefGeometry.ReefContext;
import frc.robot.field.ReefGeometry.ReefSide;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.Arm.RollerState;
import frc.robot.subsystems.intake.Intake;
import frc.robot.superstructure.GameContext.ArmSide;
import frc.robot.superstructure.GameContext.CoralLevel;
import frc.robot.superstructure.GameContext.HeldPiece;
import frc.robot.superstructure.Superstructure.ActionKey;
import frc.robot.superstructure.Superstructure.StageKind;
import frc.robot.superstructure.SuperstructureState.StageTargets;
import frc.robot.superstructure.SuperstructureState.SystemState;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.MathUtil;

/** Coral 模式的流程：状态表、每个状态的转移与完成条件，以及 reef 侧锁定和切换手臂侧。 */
final class CoralGraph {
  // 切换手臂侧的子阶段：当前侧收好 → 抬到竖直并提交新侧 → 新侧收好。
  private enum SideChangePhase {
    CURRENT_SAFE,
    UP,
    NEW_SAFE
  }

  private final Superstructure host;

  // 没有完成条件的状态：只靠转移离开。
  private static final BooleanSupplier NEVER_COMPLETES = () -> false;
  private final Supplier<Pose2d> poseSupplier;
  private final BooleanSupplier allianceKnownSupplier;
  private final BooleanSupplier preciseSupplier;
  private final Supplier<Translation2d> reefCenterSupplier;

  private SideChangePhase sideChangePhase = SideChangePhase.CURRENT_SAFE;

  // reef 侧的锁定：一次得分链内不变，进入得分链以外的状态时清除。
  private boolean reefSideLocked;
  private ReefSide lockedReefSide = ReefSide.NEITHER;
  // 手臂的净空限制：Coral L2 到 L4 得分链及其安全回收期间生效，回到等待请求的状态并且安全后解除。
  private boolean reefClampActive;

  // 本周期的 reef 感知结果：每个周期只算一次，停止状态下保持最后一次的结果。
  private ReefContext reef;
  private long reefComputedCycle = -1;

  CoralGraph(
      Superstructure host,
      Supplier<Pose2d> poseSupplier,
      BooleanSupplier allianceKnownSupplier,
      BooleanSupplier preciseSupplier,
      Supplier<Translation2d> reefCenterSupplier) {
    this.host = host;
    this.poseSupplier = poseSupplier;
    this.allianceKnownSupplier = allianceKnownSupplier;
    this.preciseSupplier = preciseSupplier;
    this.reefCenterSupplier = reefCenterSupplier;
  }

  // ===== 第一部分：状态表 =====

  /** 登记 Coral 的状态，以及对本流程全部状态生效的条件。完成条件成立时结束命令，结束前完成转入动作。 */
  void addStates(StateMachine machine) {
    // 每次构图，切换手臂侧从第一个子阶段开始。
    sideChangePhase = SideChangePhase.CURRENT_SAFE;
    host.onStageEnter(this::enterStage);
    host.beforeOutputs(this::beforeOutputs);
    host.freezeWhile(this::waitingForLocalization);
    host.limitArmBy(this::keepArmAwayFromReef);
    host.reefSideFor(() -> lockedReefSide);
    host.recordExtras(this::recordReefOutputs);

    host.stage(machine, SystemState.CORAL_IDLE, StageKind.IDLE, ActionKey.NONE, host::idleOutdated)
        .targetsFrom(this::idleTargets);
    host.stage(
        machine,
        SystemState.CORAL_GROUND_INTAKE,
        StageKind.ACTION,
        ActionKey.RT,
        this::groundIntakeTookCoral);
    host.stage(
        machine,
        SystemState.CORAL_PRE_HANDOFF,
        StageKind.ACTION,
        ActionKey.RT,
        () -> host.heldAndReady(ActionKey.RT));
    host.stage(
        machine,
        SystemState.CORAL_HANDOFF,
        StageKind.ACTION,
        ActionKey.CARRIED,
        this::handoffTookCoral);
    host.stage(
        machine,
        SystemState.CORAL_ARM_SOURCE,
        StageKind.ACTION,
        ActionKey.A,
        this::armSourceTookCoral);
    host.stage(
        machine,
        SystemState.CORAL_SOURCE_INTAKE,
        StageKind.ACTION,
        ActionKey.Y,
        this::sourceIntakeTookCoral);
    host.stage(
        machine,
        SystemState.CORAL_PRE_TRANSFER,
        StageKind.ACTION,
        ActionKey.CARRIED,
        () -> host.heldAndReady(ActionKey.CARRIED));
    host.stage(
        machine,
        SystemState.CORAL_REVERSE_HANDOFF,
        StageKind.ACTION,
        ActionKey.LT,
        this::reverseHandoffMovedCoral);
    host.stage(
        machine, SystemState.CORAL_PRE_TROUGH, StageKind.ACTION, ActionKey.LT, NEVER_COMPLETES);
    host.stage(
        machine,
        SystemState.CORAL_TROUGH,
        StageKind.ACTION,
        ActionKey.RB,
        this::troughReleasedCoral);
    host.stage(
        machine, SystemState.CORAL_PREPARE_SCORE, StageKind.ACTION, ActionKey.LT, NEVER_COMPLETES);
    host.stage(
        machine,
        SystemState.CORAL_START_SCORE,
        StageKind.ACTION,
        ActionKey.RB,
        () -> host.heldAndReady(ActionKey.RB));
    host.stage(
        machine,
        SystemState.CORAL_PLACE_SCORE,
        StageKind.ACTION,
        ActionKey.RB,
        this::placementFinished);
    host.stage(
        machine,
        SystemState.CORAL_AFTER_SCORE,
        StageKind.ACTION,
        ActionKey.RB,
        this::afterScoreFinished);
    host.stage(
            machine, SystemState.SIDE_CHANGE, StageKind.SAFE, ActionKey.NONE, this::sideChangeStep)
        .targetsFrom(this::sideChangeTargets);
  }

  // ===== 第二部分：每个状态的转移与完成条件 =====

  /** 声明转移。每个状态先写松开动作键的出口，再写推进条件。 */
  void declareTransitions(StateMachine machine) {
    declareBackToSideChange(machine);
    declareIdleRequests();
    declareGroundIntake();
    declarePreHandoff();
    declareHandoff();
    declareArmSource();
    declareSourceIntake();
    declarePreTransfer();
    declareReverseHandoff();
    declarePreTrough();
    declareTrough();
    declarePrepareScore();
    declareStartScore();
    declarePlaceScore();
    declareAfterScore();
  }

  // 切换手臂侧的进入与出口：Back 键从除取消和切侧以外的任何状态进入，收好后回到等待状态。
  // 先于其余 Coral 转移声明，保持它和全局转移的先后次序。
  private void declareBackToSideChange(StateMachine machine) {
    machine
        .switchFromAny(host.allExcept(SystemState.CANCEL, SystemState.SIDE_CHANGE))
        .to(host.stageState(SystemState.SIDE_CHANGE))
        .when(host.onKey(host::backPressed));
    host.stageState(SystemState.SIDE_CHANGE).switchTo(host.idleState()).whenComplete();
  }

  // 等待请求：按归属和按键启动动作，依次判定 RT、A、Y；持料时再判定 LT。
  private void declareIdleRequests() {
    State idle = host.stageState(SystemState.CORAL_IDLE);
    idle.switchTo(host.stageState(SystemState.CORAL_GROUND_INTAKE))
        .when(host.request(() -> host.held(ActionKey.RT) && host.heldPiece() == HeldPiece.NONE));
    idle.switchTo(host.stageState(SystemState.CORAL_ARM_SOURCE))
        .when(host.request(() -> host.held(ActionKey.A) && host.heldPiece() == HeldPiece.NONE));
    idle.switchTo(host.stageState(SystemState.CORAL_SOURCE_INTAKE))
        .when(host.request(() -> host.held(ActionKey.Y) && host.heldPiece() == HeldPiece.NONE));
    // 持 Coral 在 intake：LT 续转运，L1 直接去槽位准备。
    idle.switchTo(host.stageState(SystemState.CORAL_PRE_TROUGH))
        .when(
            host.request(
                () ->
                    host.held(ActionKey.LT)
                        && host.heldPiece() == HeldPiece.CORAL_INTAKE
                        && host.game().coralLevel() == CoralLevel.L1));
    idle.switchTo(host.stageState(SystemState.CORAL_PRE_TRANSFER))
        .when(
            host.request(
                () ->
                    host.held(ActionKey.LT)
                        && host.heldPiece() == HeldPiece.CORAL_INTAKE
                        && host.game().coralLevel() != CoralLevel.L1));
    // 持 Coral 在手臂：L1 反转转运回 intake，其余档位准备得分。
    idle.switchTo(host.stageState(SystemState.CORAL_REVERSE_HANDOFF))
        .when(
            host.request(
                () ->
                    host.held(ActionKey.LT)
                        && host.heldPiece() == HeldPiece.CORAL_ARM
                        && host.game().coralLevel() == CoralLevel.L1));
    idle.switchTo(host.stageState(SystemState.CORAL_PREPARE_SCORE))
        .when(
            host.request(
                () ->
                    host.held(ActionKey.LT)
                        && host.heldPiece() == HeldPiece.CORAL_ARM
                        && host.game().coralLevel() != CoralLevel.L1));
    idle.switchTo(host.idleState()).whenComplete();
  }

  // 启动待机时手臂保持朝上，其余时间按状态表。
  private StageTargets idleTargets() {
    if (!host.startupIdle()) {
      return SuperstructureState.targets(SystemState.CORAL_IDLE, host.game());
    }
    return StageTargets.of(
        SuperstructureConstants.DOWN,
        Arm.PivotState.UP,
        RollerState.IDLE,
        Intake.PivotState.UP,
        Intake.RollerState.OFF);
  }

  // 地面取料：松开 RT 回等待状态；确认 intake 有料后进入 PRE_HANDOFF。
  private void declareGroundIntake() {
    State groundIntake = host.stageState(SystemState.CORAL_GROUND_INTAKE);
    groundIntake.switchTo(host.idleState()).when(host.keyReleased(ActionKey.RT));
    groundIntake.switchTo(host.stageState(SystemState.CORAL_PRE_HANDOFF)).whenComplete();
  }

  // 完成条件：RT 仍按住，intake 放稳并且确认有料。确认 Coral 在 intake。
  private boolean groundIntakeTookCoral() {
    boolean confirmed =
        host.held(ActionKey.RT) && host.intake().isDownAndStable() && host.intake().hasPiece();
    if (!confirmed) {
      return false;
    }
    host.confirmPiece(HeldPiece.CORAL_INTAKE);
    return true;
  }

  private void declarePreHandoff() {
    State preHandoff = host.stageState(SystemState.CORAL_PRE_HANDOFF);
    preHandoff.switchTo(host.idleState()).when(host.keyReleased(ActionKey.RT));
    preHandoff.switchTo(host.stageState(SystemState.CORAL_HANDOFF)).whenComplete();
  }

  // 转运完成：按住 LT 且不是 L1 时接着准备得分，其余回等待状态。
  private void declareHandoff() {
    State handoff = host.stageState(SystemState.CORAL_HANDOFF);
    handoff.switchTo(host.idleState()).when(host.keyReleased(ActionKey.CARRIED));
    handoff
        .switchTo(host.stageState(SystemState.CORAL_PREPARE_SCORE))
        .whenCompleteAnd(
            () -> host.held(ActionKey.LT) && host.game().coralLevel() != CoralLevel.L1);
    handoff.switchTo(host.idleState()).whenComplete();
  }

  // 完成条件：动作键仍按住，到位并且手臂确认有料。确认 Coral 在手臂。
  private boolean handoffTookCoral() {
    boolean confirmed = host.heldAndReady(ActionKey.CARRIED) && host.arm().hasPiece();
    if (!confirmed) {
      return false;
    }
    host.confirmPiece(HeldPiece.CORAL_ARM);
    return true;
  }

  private void declareArmSource() {
    State armSource = host.stageState(SystemState.CORAL_ARM_SOURCE);
    armSource.switchTo(host.idleState()).when(host.keyReleased(ActionKey.A));
    armSource.switchTo(host.idleState()).whenComplete();
  }

  // 完成条件：A 仍按住并且手臂确认有料。确认 Coral 在手臂。
  private boolean armSourceTookCoral() {
    boolean confirmed = host.held(ActionKey.A) && host.arm().hasPiece();
    if (!confirmed) {
      return false;
    }
    host.confirmPiece(HeldPiece.CORAL_ARM);
    return true;
  }

  private void declareSourceIntake() {
    State sourceIntake = host.stageState(SystemState.CORAL_SOURCE_INTAKE);
    sourceIntake.switchTo(host.idleState()).when(host.keyReleased(ActionKey.Y));
    sourceIntake.switchTo(host.stageState(SystemState.CORAL_PRE_TRANSFER)).whenComplete();
  }

  // 完成条件：Y 仍按住并且 intake 确认有料。确认 Coral 在 intake。
  private boolean sourceIntakeTookCoral() {
    boolean confirmed = host.held(ActionKey.Y) && host.intake().hasPiece();
    if (!confirmed) {
      return false;
    }
    host.confirmPiece(HeldPiece.CORAL_INTAKE);
    return true;
  }

  private void declarePreTransfer() {
    State preTransfer = host.stageState(SystemState.CORAL_PRE_TRANSFER);
    preTransfer.switchTo(host.idleState()).when(host.keyReleased(ActionKey.CARRIED));
    preTransfer.switchTo(host.stageState(SystemState.CORAL_HANDOFF)).whenComplete();
  }

  private void declareReverseHandoff() {
    State reverseHandoff = host.stageState(SystemState.CORAL_REVERSE_HANDOFF);
    reverseHandoff.switchTo(host.idleState()).when(host.keyReleased(ActionKey.LT));
    reverseHandoff.switchTo(host.stageState(SystemState.CORAL_PRE_TROUGH)).whenComplete();
  }

  // 完成条件（L1 的反转转运）：LT 仍按住并且 intake 确认有料。Coral 回到 intake。
  private boolean reverseHandoffMovedCoral() {
    boolean confirmed = host.held(ActionKey.LT) && host.intake().hasPiece();
    if (!confirmed) {
      return false;
    }
    host.confirmPiece(HeldPiece.CORAL_INTAKE);
    return true;
  }

  private void declarePreTrough() {
    State preTrough = host.stageState(SystemState.CORAL_PRE_TROUGH);
    preTrough.switchTo(host.idleState()).when(host.keyReleased(ActionKey.LT));
    preTrough
        .switchTo(host.stageState(SystemState.CORAL_TROUGH))
        .when(host.onKey(() -> host.held(ActionKey.RB) && host.ready()));
  }

  private void declareTrough() {
    State trough = host.stageState(SystemState.CORAL_TROUGH);
    trough.switchTo(host.idleState()).when(host.keyReleased(ActionKey.RB));
    trough.switchTo(host.idleState()).whenComplete();
  }

  // 完成条件（L1 吐料）：RB 仍按住，intake 确认无料。清除持料归属。
  private boolean troughReleasedCoral() {
    if (!host.held(ActionKey.RB) || !host.intake().pieceCleared()) {
      return false;
    }
    host.releasePiece();
    return true;
  }

  private void declarePrepareScore() {
    State prepareScore = host.stageState(SystemState.CORAL_PREPARE_SCORE);
    prepareScore.switchTo(host.idleState()).when(host.keyReleased(ActionKey.LT));
    prepareScore
        .switchTo(host.stageState(SystemState.CORAL_START_SCORE))
        .when(host.onKey(() -> host.held(ActionKey.RB) && host.ready()));
  }

  private void declareStartScore() {
    State startScore = host.stageState(SystemState.CORAL_START_SCORE);
    startScore.switchTo(host.idleState()).when(host.keyReleased(ActionKey.RB));
    startScore.switchTo(host.stageState(SystemState.CORAL_PLACE_SCORE)).whenComplete();
  }

  private void declarePlaceScore() {
    State placeScore = host.stageState(SystemState.CORAL_PLACE_SCORE);
    placeScore.switchTo(host.idleState()).when(host.keyReleased(ActionKey.RB));
    placeScore.switchTo(host.stageState(SystemState.CORAL_AFTER_SCORE)).whenComplete();
  }

  // 完成条件（放置）：到位并且 RB 仍按住；确认无料即清除归属。L2、L3 还要退到安全放置距离才放行。
  private boolean placementFinished() {
    if (!host.heldAndReady(ActionKey.RB)) {
      return false;
    }
    host.releasePieceWhenCleared();
    CoralLevel level = host.game().coralLevel();
    boolean waitsForDistance = level == CoralLevel.L2 || level == CoralLevel.L3;
    return !waitsForDistance || reef().atSafePlacementDistance();
  }

  private void declareAfterScore() {
    State afterScore = host.stageState(SystemState.CORAL_AFTER_SCORE);
    afterScore.switchTo(host.idleState()).when(host.keyReleased(ActionKey.RB));
    afterScore.switchTo(host.idleState()).whenComplete();
  }

  // 完成条件（得分后回收）：确认无料即清除归属；已清空且回收到位后结束。
  private boolean afterScoreFinished() {
    host.releasePieceWhenCleared();
    return host.heldPiece() == HeldPiece.NONE && host.ready();
  }

  // ===== 切换手臂侧 =====

  // 每周期推进一个子阶段，新侧收好到位后结束。
  private boolean sideChangeStep() {
    if (!host.ready()) {
      return false;
    }
    if (sideChangePhase == SideChangePhase.CURRENT_SAFE) {
      sideChangePhase = SideChangePhase.UP;
      host.lockStageTarget();
      return false;
    }
    if (sideChangePhase == SideChangePhase.UP) {
      // 抬到竖直时提交新的一侧。
      commitOtherSide();
      sideChangePhase = SideChangePhase.NEW_SAFE;
      host.lockStageTarget();
      return false;
    }
    sideChangePhase = SideChangePhase.CURRENT_SAFE;
    return true;
  }

  private void commitOtherSide() {
    GameContext game = host.game();
    ArmSide newSide;
    if (game.side() == ArmSide.LEFT) {
      newSide = ArmSide.RIGHT;
    } else {
      newSide = ArmSide.LEFT;
    }
    game.commitSide(newSide);
  }

  // 切换手臂侧的目标：抬到竖直之前收在当前侧，之后收在新侧。
  private StageTargets sideChangeTargets() {
    Arm.PivotState pivot;
    if (sideChangePhase == SideChangePhase.UP) {
      pivot = Arm.PivotState.UP;
    } else {
      pivot = Arm.PivotState.SAFE_INSIDE_ROBOT_ANGLE;
    }
    return StageTargets.of(
        SuperstructureConstants.PRE_HANDOFF,
        pivot,
        RollerState.OFF,
        Intake.PivotState.UP,
        Intake.RollerState.OFF);
  }

  // ===== reef 侧的锁定、净空限制与定位等待 =====

  // 进入一个状态时调用一次：reef 得分链的第一个状态锁定 reef 侧，定位不足时暂时锁不了；其余状态清除锁定。
  private boolean enterStage() {
    if (!isScoringChain()) {
      reefSideLocked = false;
      lockedReefSide = ReefSide.NEITHER;
      return true;
    }
    return tryLockReefSide();
  }

  // 得分链进入时锁定 reef 侧。定位或联盟无效、自动选不出侧时返回 false，保持等待。
  private boolean tryLockReefSide() {
    if (reefSideLocked) {
      return true;
    }
    ReefContext context = senseReef();
    if (!context.localizationValid() || !context.allianceKnown()) {
      return false;
    }
    GameContext game = host.game();
    boolean hasOverride = game.consumeManualSideOverride();
    if (hasOverride) {
      lockedReefSide = reefSideOf(game.side());
    } else {
      if (context.sideCloserToReef() == ReefSide.NEITHER) {
        return false;
      }
      autoSelectSideFromReef(context);
      lockedReefSide = context.sideCloserToReef();
    }
    reefSideLocked = true;
    reefClampActive = true;
    return true;
  }

  // 按 reef 近侧自动选手臂侧。
  private void autoSelectSideFromReef(ReefContext context) {
    if (context.sideCloserToReef() == ReefSide.RIGHT) {
      host.game().setSideAuto(ArmSide.RIGHT);
    } else {
      host.game().setSideAuto(ArmSide.LEFT);
    }
  }

  // 手动切换过手臂侧时，按手臂侧确定 reef 侧。
  private static ReefSide reefSideOf(ArmSide armSide) {
    if (armSide == ArmSide.RIGHT) {
      return ReefSide.RIGHT;
    }
    return ReefSide.LEFT;
  }

  // 写本周期输出之前调用一次：回到等待请求的状态后，手臂已到下方区域或机器人已远离 reef，就解除净空限制。
  private void beforeOutputs() {
    boolean armInDownRegion =
        Math.abs(MathUtil.angleModulus(host.arm().positionRad())) < Math.PI / 2;
    if (reefClampActive
        && host.waitingForRequest()
        && (armInDownRegion || reef().atSafeReefDistance())) {
      reefClampActive = false;
    }
  }

  // 定位等待：reef 得分链里定位或联盟失效、侧还没锁定时冻结三个机构；净空限制生效期间，只在定位失效时冻结。
  private boolean waitingForLocalization() {
    if (isScoringChain()) {
      if (!reefSideLocked) {
        return true;
      }
    } else if (!reefClampActive) {
      return false;
    }
    ReefContext context = reef();
    return !context.localizationValid() || !context.allianceKnown();
  }

  // 离 reef 近时手臂不朝 reef 转；定位不可信时手臂保持当前角度。
  private double keepArmAwayFromReef(double armTargetRad) {
    return ReefGeometry.clampReefProximity(
        armTargetRad, host.arm().positionRad(), reef(), reefClampActive);
  }

  // Coral L2 到 L4 得分链：PREPARE → START → PLACE → AFTER。
  private boolean isScoringChain() {
    if (host.game().coralLevel() == CoralLevel.L1) {
      return false;
    }
    SystemState state = host.state();
    return state == SystemState.CORAL_PREPARE_SCORE
        || state == SystemState.CORAL_START_SCORE
        || state == SystemState.CORAL_PLACE_SCORE
        || state == SystemState.CORAL_AFTER_SCORE;
  }

  // 现算一次 reef 感知。
  private ReefContext senseReef() {
    return ReefGeometry.compute(
        poseSupplier.get(),
        reefCenterSupplier.get(),
        allianceKnownSupplier.getAsBoolean(),
        preciseSupplier.getAsBoolean());
  }

  // 本周期的 reef 感知结果：同一个周期内不重复计算。
  private ReefContext reef() {
    if (reefComputedCycle != host.cycle()) {
      reef = senseReef();
      reefComputedCycle = host.cycle();
    }
    return reef;
  }

  boolean reefClampActive() {
    return reefClampActive;
  }

  // ===== 日志 =====

  // reef 相关的日志字段。
  private void recordReefOutputs() {
    ReefContext context = reef();
    Logger.recordOutput("Superstructure/Reef/SideCloserToReef", context.sideCloserToReef().name());
    Logger.recordOutput("Superstructure/Reef/AtSafeReefDistance", context.atSafeReefDistance());
    Logger.recordOutput(
        "Superstructure/Reef/AtSafePlacementDistance", context.atSafePlacementDistance());
    Logger.recordOutput("Superstructure/Reef/LocalizationValid", context.localizationValid());
    Logger.recordOutput("Superstructure/Reef/AllianceKnown", context.allianceKnown());
    Logger.recordOutput("Superstructure/Reef/LockedReefSide", lockedReefSide.name());
    Logger.recordOutput("Superstructure/Reef/ManualSideOverride", host.game().manualSideOverride());
    Logger.recordOutput("Superstructure/Reef/ReefClampActive", reefClampActive);
    Logger.recordOutput("Superstructure/Reef/WaitingReason", waitingReason());
  }

  // 放置距离和侧的等待原因，供日志诊断。
  private String waitingReason() {
    // 非得分链：净空限制生效的安全回收期间，手臂确实被 reef 限制时显示净空等待。
    boolean armHeldByReef =
        reefClampActive
            && Math.abs(
                    keepArmAwayFromReef(host.stageTarget().armRad()) - host.stageTarget().armRad())
                > 1e-9;
    if (!isScoringChain()) {
      if (armHeldByReef) {
        return "ReefClearance";
      }
      return "None";
    }
    ReefContext context = reef();
    if (!context.localizationValid()) {
      return "LocalizationInvalid";
    }
    if (!context.allianceKnown()) {
      return "AllianceUnknown";
    }
    if (!reefSideLocked) {
      return "SideIndeterminate";
    }
    // L2、L3 的放置距离门未达到；L4 没有这道门。
    boolean waitingPlacementDistance =
        host.state() == SystemState.CORAL_PLACE_SCORE
            && host.game().coralLevel() != CoralLevel.L4
            && !context.atSafePlacementDistance();
    if (waitingPlacementDistance) {
      return "PlacementDistance";
    }
    return "None";
  }
}
