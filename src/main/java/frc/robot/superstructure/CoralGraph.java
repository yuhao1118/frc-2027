// Coral 模式的 14 个状态：入口请求、地面与源站取料、转运、L1 吐料和 L2–L4 得分链。
// 每个状态在这里登记命令并声明状态内转移；取消、切侧、切模式和故障四条全局转移在 CoordinatorGraph。
package frc.robot.superstructure;

import frc.robot.superstructure.SuperstructureState.CoralLevel;
import frc.robot.superstructure.SuperstructureState.SystemState;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** Coral 模式的状态与状态内转移。 */
final class CoralGraph {
  private final Superstructure superstructure;

  CoralGraph(Superstructure superstructure) {
    this.superstructure = superstructure;
  }

  /** Coral 模式的 14 个状态。完成条件成立时结束命令，结束前完成转入动作。 */
  void addStates(StateMachine machine) {
    superstructure.addStage(
        machine, SystemState.CORAL_IDLE, ActionKey.NONE, superstructure::idleOutdated);
    superstructure.addStage(
        machine, SystemState.CORAL_GROUND_INTAKE, ActionKey.RT, this::groundIntakeTookCoral);
    superstructure.addStage(
        machine,
        SystemState.CORAL_PRE_HANDOFF,
        ActionKey.RT,
        () -> superstructure.heldAndReady(ActionKey.RT));
    superstructure.addStage(
        machine, SystemState.CORAL_HANDOFF, ActionKey.CARRIED, this::handoffTookCoral);
    superstructure.addStage(
        machine, SystemState.CORAL_ARM_SOURCE, ActionKey.A, this::armSourceTookCoral);
    superstructure.addStage(
        machine, SystemState.CORAL_SOURCE_INTAKE, ActionKey.Y, this::sourceIntakeTookCoral);
    superstructure.addStage(
        machine,
        SystemState.CORAL_PRE_TRANSFER,
        ActionKey.CARRIED,
        () -> superstructure.heldAndReady(ActionKey.CARRIED));
    superstructure.addStage(
        machine, SystemState.CORAL_REVERSE_HANDOFF, ActionKey.LT, this::reverseHandoffMovedCoral);
    superstructure.addStage(machine, SystemState.CORAL_PRE_TROUGH, ActionKey.LT);
    superstructure.addStage(
        machine, SystemState.CORAL_TROUGH, ActionKey.RB, this::troughReleasedCoral);
    superstructure.addStage(machine, SystemState.CORAL_PREPARE_SCORE, ActionKey.LT);
    superstructure.addStage(
        machine,
        SystemState.CORAL_START_SCORE,
        ActionKey.RB,
        () -> superstructure.heldAndReady(ActionKey.RB));
    superstructure.addStage(
        machine, SystemState.CORAL_PLACE_SCORE, ActionKey.RB, this::placementFinished);
    superstructure.addStage(
        machine, SystemState.CORAL_AFTER_SCORE, ActionKey.RB, this::afterScoreFinished);
  }

  /** 状态内转移，每个状态先声明松键，再声明推进条件。 */
  void declareTransitions() {
    declareIdleRequests();

    State groundIntake = superstructure.stageState(SystemState.CORAL_GROUND_INTAKE);
    groundIntake
        .switchTo(superstructure.idleState())
        .when(superstructure.keyReleased(ActionKey.RT));
    groundIntake.switchTo(superstructure.stageState(SystemState.CORAL_PRE_HANDOFF)).whenComplete();

    State preHandoff = superstructure.stageState(SystemState.CORAL_PRE_HANDOFF);
    preHandoff.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.RT));
    preHandoff.switchTo(superstructure.stageState(SystemState.CORAL_HANDOFF)).whenComplete();

    // 转运完成：按住 LT 且不是 L1 时接着准备得分，其余回 Idle。
    State handoff = superstructure.stageState(SystemState.CORAL_HANDOFF);
    handoff
        .switchTo(superstructure.idleState())
        .when(superstructure.keyReleased(ActionKey.CARRIED));
    handoff
        .switchTo(superstructure.stageState(SystemState.CORAL_PREPARE_SCORE))
        .whenCompleteAnd(
            () ->
                superstructure.held(ActionKey.LT)
                    && superstructure.selection().coralLevel() != CoralLevel.L1);
    handoff.switchTo(superstructure.idleState()).whenComplete();

    State armSource = superstructure.stageState(SystemState.CORAL_ARM_SOURCE);
    armSource.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.A));
    armSource.switchTo(superstructure.idleState()).whenComplete();

    State sourceIntake = superstructure.stageState(SystemState.CORAL_SOURCE_INTAKE);
    sourceIntake.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.Y));
    sourceIntake.switchTo(superstructure.stageState(SystemState.CORAL_PRE_TRANSFER)).whenComplete();

    State preTransfer = superstructure.stageState(SystemState.CORAL_PRE_TRANSFER);
    preTransfer
        .switchTo(superstructure.idleState())
        .when(superstructure.keyReleased(ActionKey.CARRIED));
    preTransfer.switchTo(superstructure.stageState(SystemState.CORAL_HANDOFF)).whenComplete();

    State reverseHandoff = superstructure.stageState(SystemState.CORAL_REVERSE_HANDOFF);
    reverseHandoff
        .switchTo(superstructure.idleState())
        .when(superstructure.keyReleased(ActionKey.LT));
    reverseHandoff.switchTo(superstructure.stageState(SystemState.CORAL_PRE_TROUGH)).whenComplete();

    State preTrough = superstructure.stageState(SystemState.CORAL_PRE_TROUGH);
    preTrough.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.LT));
    preTrough
        .switchTo(superstructure.stageState(SystemState.CORAL_TROUGH))
        .when(
            superstructure.onKey(
                () -> superstructure.held(ActionKey.RB) && superstructure.ready()));

    State trough = superstructure.stageState(SystemState.CORAL_TROUGH);
    trough.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.RB));
    trough.switchTo(superstructure.idleState()).whenComplete();

    State prepareScore = superstructure.stageState(SystemState.CORAL_PREPARE_SCORE);
    prepareScore
        .switchTo(superstructure.idleState())
        .when(superstructure.keyReleased(ActionKey.LT));
    prepareScore
        .switchTo(superstructure.stageState(SystemState.CORAL_START_SCORE))
        .when(
            superstructure.onKey(
                () -> superstructure.held(ActionKey.RB) && superstructure.ready()));

    State startScore = superstructure.stageState(SystemState.CORAL_START_SCORE);
    startScore.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.RB));
    startScore.switchTo(superstructure.stageState(SystemState.CORAL_PLACE_SCORE)).whenComplete();

    State placeScore = superstructure.stageState(SystemState.CORAL_PLACE_SCORE);
    placeScore.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.RB));
    placeScore.switchTo(superstructure.stageState(SystemState.CORAL_AFTER_SCORE)).whenComplete();

    State afterScore = superstructure.stageState(SystemState.CORAL_AFTER_SCORE);
    afterScore.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.RB));
    afterScore.switchTo(superstructure.idleState()).whenComplete();
  }

  // Idle 入口：按归属和按键启动动作，依次判定 RT、A、Y，再判定持料时的 LT。
  private void declareIdleRequests() {
    State idle = superstructure.stageState(SystemState.CORAL_IDLE);
    idle.switchTo(superstructure.stageState(SystemState.CORAL_GROUND_INTAKE))
        .when(
            superstructure.request(
                () ->
                    superstructure.held(ActionKey.RT)
                        && superstructure.heldPiece() == HeldPiece.NONE));
    idle.switchTo(superstructure.stageState(SystemState.CORAL_ARM_SOURCE))
        .when(
            superstructure.request(
                () ->
                    superstructure.held(ActionKey.A)
                        && superstructure.heldPiece() == HeldPiece.NONE));
    idle.switchTo(superstructure.stageState(SystemState.CORAL_SOURCE_INTAKE))
        .when(
            superstructure.request(
                () ->
                    superstructure.held(ActionKey.Y)
                        && superstructure.heldPiece() == HeldPiece.NONE));
    // 持 CORAL_INTAKE：LT 续转运，L1 直接去槽位准备。
    idle.switchTo(superstructure.stageState(SystemState.CORAL_PRE_TROUGH))
        .when(
            superstructure.request(
                () ->
                    superstructure.held(ActionKey.LT)
                        && superstructure.heldPiece() == HeldPiece.CORAL_INTAKE
                        && superstructure.selection().coralLevel() == CoralLevel.L1));
    idle.switchTo(superstructure.stageState(SystemState.CORAL_PRE_TRANSFER))
        .when(
            superstructure.request(
                () ->
                    superstructure.held(ActionKey.LT)
                        && superstructure.heldPiece() == HeldPiece.CORAL_INTAKE
                        && superstructure.selection().coralLevel() != CoralLevel.L1));
    // 持 CORAL_ARM：L1 反转转运回 intake，其余档位准备得分。
    idle.switchTo(superstructure.stageState(SystemState.CORAL_REVERSE_HANDOFF))
        .when(
            superstructure.request(
                () ->
                    superstructure.held(ActionKey.LT)
                        && superstructure.heldPiece() == HeldPiece.CORAL_ARM
                        && superstructure.selection().coralLevel() == CoralLevel.L1));
    idle.switchTo(superstructure.stageState(SystemState.CORAL_PREPARE_SCORE))
        .when(
            superstructure.request(
                () ->
                    superstructure.held(ActionKey.LT)
                        && superstructure.heldPiece() == HeldPiece.CORAL_ARM
                        && superstructure.selection().coralLevel() != CoralLevel.L1));
    idle.switchTo(superstructure.idleState()).whenComplete();
  }

  // ===== 完成条件与结束前的动作 =====

  // 地面取料：RT 仍按住，intake 有料、放稳且观测有效。确认 Coral 在 intake。
  private boolean groundIntakeTookCoral() {
    boolean confirmed =
        superstructure.held(ActionKey.RT)
            && superstructure.intake().isDownAndStable()
            && superstructure.intakeHasCoralConfirmed();
    if (!confirmed) {
      return false;
    }
    superstructure.holdPiece(HeldPiece.CORAL_INTAKE);
    superstructure.resetMaterialFeed();
    return true;
  }

  // 转运：动作键仍按住，到位、手臂有料且观测有效。确认 Coral 在手臂。
  private boolean handoffTookCoral() {
    boolean confirmed =
        superstructure.heldAndReady(ActionKey.CARRIED) && superstructure.armTookPiece();
    if (!confirmed) {
      return false;
    }
    superstructure.holdPiece(HeldPiece.CORAL_ARM);
    superstructure.resetMaterialFeed();
    return true;
  }

  // 臂源站取料：A 仍按住，手臂有料且观测有效。确认 Coral 在手臂。
  private boolean armSourceTookCoral() {
    boolean confirmed = superstructure.held(ActionKey.A) && superstructure.armTookPiece();
    if (!confirmed) {
      return false;
    }
    superstructure.holdPiece(HeldPiece.CORAL_ARM);
    superstructure.resetMaterialFeed();
    return true;
  }

  // 源站取料：Y 仍按住，intake 有料且观测有效。确认 Coral 在 intake。
  private boolean sourceIntakeTookCoral() {
    boolean confirmed =
        superstructure.held(ActionKey.Y) && superstructure.intakeHasCoralConfirmed();
    if (!confirmed) {
      return false;
    }
    superstructure.holdPiece(HeldPiece.CORAL_INTAKE);
    superstructure.resetMaterialFeed();
    return true;
  }

  // 反转转运（L1）：LT 仍按住，intake 有料且观测有效。Coral 回到 intake。
  private boolean reverseHandoffMovedCoral() {
    boolean confirmed =
        superstructure.held(ActionKey.LT) && superstructure.intakeHasCoralConfirmed();
    if (!confirmed) {
      return false;
    }
    superstructure.holdPiece(HeldPiece.CORAL_INTAKE);
    superstructure.resetMaterialFeed();
    return true;
  }

  // L1 吐料：RB 仍按住，intake 确认无料。清除归属。
  private boolean troughReleasedCoral() {
    if (!superstructure.held(ActionKey.RB) || !superstructure.clearingConfirmedIntake()) {
      return false;
    }
    superstructure.releasePiece();
    return true;
  }

  // 放置：到位后确认无料即清除归属；L2、L3 还要退到安全放置距离才放行。
  private boolean placementFinished() {
    if (!superstructure.heldAndReady(ActionKey.RB)) {
      return false;
    }
    superstructure.releasePieceWhenCleared();
    CoralLevel level = superstructure.selection().coralLevel();
    boolean waitsForDistance = level == CoralLevel.L2 || level == CoralLevel.L3;
    return !waitsForDistance || superstructure.atSafePlacementDistance();
  }

  // 得分后回收：确认无料即清除归属；已清空且回收到位后结束。
  private boolean afterScoreFinished() {
    superstructure.releasePieceWhenCleared();
    return superstructure.heldPiece() == HeldPiece.NONE && superstructure.ready();
  }
}
