// Algae 模式的 13 个状态：入口请求、reef 与地面取料、清障、Barge 和 Processor 得分。
// 每个状态在这里登记命令并声明状态内转移；取消、切侧、切模式和故障四条全局转移在 CoordinatorGraph。
package frc.robot.superstructure;

import frc.robot.superstructure.SuperstructureState.AlgaeScoreTarget;
import frc.robot.superstructure.SuperstructureState.SystemState;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** Algae 模式的状态与状态内转移。 */
final class AlgaeGraph {
  private final Superstructure superstructure;

  AlgaeGraph(Superstructure superstructure) {
    this.superstructure = superstructure;
  }

  /** Algae 模式的 13 个状态。完成条件成立时结束命令，结束前完成转入动作。 */
  void addStates(StateMachine machine) {
    superstructure.addStage(
        machine, SystemState.ALGAE_IDLE, ActionKey.NONE, superstructure::idleOutdated);
    superstructure.addStage(
        machine,
        SystemState.ALGAE_PRE_GET,
        ActionKey.Y,
        () -> superstructure.heldAndReady(ActionKey.Y));
    superstructure.addStage(machine, SystemState.ALGAE_GET, ActionKey.Y, this::getTookAlgae);
    superstructure.addStage(
        machine,
        SystemState.ALGAE_POST_GET,
        ActionKey.Y,
        () -> superstructure.heldAndReady(ActionKey.Y));
    superstructure.addStage(
        machine, SystemState.ALGAE_REST, ActionKey.NONE, superstructure::idleOutdated);
    superstructure.addStage(
        machine,
        SystemState.ALGAE_PRE_GROUND,
        ActionKey.RT,
        () -> superstructure.held(ActionKey.RT) && superstructure.intake().isDownAndStable());
    superstructure.addStage(
        machine, SystemState.ALGAE_GROUND, ActionKey.RT, this::groundIntakeFinished);
    superstructure.addStage(
        machine,
        SystemState.ALGAE_EXIT_GROUND,
        ActionKey.RT,
        () -> superstructure.heldAndReady(ActionKey.RT));
    superstructure.addStage(machine, SystemState.ALGAE_DESCORE, ActionKey.A);
    superstructure.addStage(machine, SystemState.ALGAE_PRE_BARGE, ActionKey.LT);
    superstructure.addStage(
        machine, SystemState.ALGAE_SCORE_BARGE, ActionKey.RB, this::scoreReleasedAlgae);
    superstructure.addStage(machine, SystemState.ALGAE_PRE_PROCESSOR, ActionKey.LT);
    superstructure.addStage(
        machine, SystemState.ALGAE_SCORE_PROCESSOR, ActionKey.RB, this::scoreReleasedAlgae);
  }

  /** 状态内转移，每个状态先声明松键，再声明推进条件。 */
  void declareTransitions() {
    declareIdleRequests();

    State preGet = superstructure.stageState(SystemState.ALGAE_PRE_GET);
    preGet.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.Y));
    preGet.switchTo(superstructure.stageState(SystemState.ALGAE_GET)).whenComplete();

    // 取料：松开 Y 且手臂无料才回 Idle；手臂已有料时等到观测有效，带着料去 POST_GET。
    State get = superstructure.stageState(SystemState.ALGAE_GET);
    get.switchTo(superstructure.idleState())
        .when(
            superstructure.onKey(
                () -> !superstructure.held(ActionKey.Y) && !superstructure.arm().hasObject()));
    get.switchTo(superstructure.stageState(SystemState.ALGAE_POST_GET)).whenComplete();

    State postGet = superstructure.stageState(SystemState.ALGAE_POST_GET);
    postGet.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.Y));
    postGet.switchTo(superstructure.idleState()).whenComplete();

    State preGround = superstructure.stageState(SystemState.ALGAE_PRE_GROUND);
    preGround.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.RT));
    preGround.switchTo(superstructure.stageState(SystemState.ALGAE_GROUND)).whenComplete();

    // 地面取料：松开 RT 或手臂有料都去 EXIT_GROUND，由完成条件统一处理。
    superstructure
        .stageState(SystemState.ALGAE_GROUND)
        .switchTo(superstructure.stageState(SystemState.ALGAE_EXIT_GROUND))
        .whenComplete();

    State exitGround = superstructure.stageState(SystemState.ALGAE_EXIT_GROUND);
    exitGround.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.RT));
    exitGround.switchTo(superstructure.idleState()).whenComplete();

    superstructure
        .stageState(SystemState.ALGAE_DESCORE)
        .switchTo(superstructure.idleState())
        .when(superstructure.keyReleased(ActionKey.A));

    State preBarge = superstructure.stageState(SystemState.ALGAE_PRE_BARGE);
    preBarge.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.LT));
    preBarge
        .switchTo(superstructure.stageState(SystemState.ALGAE_SCORE_BARGE))
        .when(
            superstructure.onKey(
                () -> superstructure.held(ActionKey.RB) && superstructure.ready()));

    State scoreBarge = superstructure.stageState(SystemState.ALGAE_SCORE_BARGE);
    scoreBarge.switchTo(superstructure.idleState()).when(superstructure.keyReleased(ActionKey.RB));
    scoreBarge.switchTo(superstructure.idleState()).whenComplete();

    State preProcessor = superstructure.stageState(SystemState.ALGAE_PRE_PROCESSOR);
    preProcessor
        .switchTo(superstructure.idleState())
        .when(superstructure.keyReleased(ActionKey.LT));
    preProcessor
        .switchTo(superstructure.stageState(SystemState.ALGAE_SCORE_PROCESSOR))
        .when(
            superstructure.onKey(
                () -> superstructure.held(ActionKey.RB) && superstructure.ready()));

    State scoreProcessor = superstructure.stageState(SystemState.ALGAE_SCORE_PROCESSOR);
    scoreProcessor
        .switchTo(superstructure.idleState())
        .when(superstructure.keyReleased(ActionKey.RB));
    scoreProcessor.switchTo(superstructure.idleState()).whenComplete();
  }

  // 空载时 RT、Y、A 依次判定取料和清障；持 Algae 时按 LT 准备得分，目标决定去 Barge 还是 Processor。
  private void declareIdleRequests() {
    State idle = superstructure.stageState(SystemState.ALGAE_IDLE);
    idle.switchTo(superstructure.stageState(SystemState.ALGAE_PRE_GROUND))
        .when(
            superstructure.request(
                () ->
                    superstructure.held(ActionKey.RT)
                        && superstructure.heldPiece() == HeldPiece.NONE));
    idle.switchTo(superstructure.stageState(SystemState.ALGAE_PRE_GET))
        .when(
            superstructure.request(
                () ->
                    superstructure.held(ActionKey.Y)
                        && superstructure.heldPiece() == HeldPiece.NONE));
    idle.switchTo(superstructure.stageState(SystemState.ALGAE_DESCORE))
        .when(
            superstructure.request(
                () ->
                    superstructure.held(ActionKey.A)
                        && superstructure.heldPiece() == HeldPiece.NONE));
    declareScoringRequests(idle);
    idle.switchTo(superstructure.idleState()).whenComplete();

    // 持 Algae 的待机：按 LT 准备得分。
    State rest = superstructure.stageState(SystemState.ALGAE_REST);
    declareScoringRequests(rest);
    rest.switchTo(superstructure.idleState()).whenComplete();
  }

  private void declareScoringRequests(State state) {
    state
        .switchTo(superstructure.stageState(SystemState.ALGAE_PRE_PROCESSOR))
        .when(
            superstructure.request(
                () ->
                    superstructure.held(ActionKey.LT)
                        && superstructure.heldPiece() == HeldPiece.ALGAE_ARM
                        && superstructure.selection().algaeScoreTarget()
                            == AlgaeScoreTarget.PROCESSOR));
    state
        .switchTo(superstructure.stageState(SystemState.ALGAE_PRE_BARGE))
        .when(
            superstructure.request(
                () ->
                    superstructure.held(ActionKey.LT)
                        && superstructure.heldPiece() == HeldPiece.ALGAE_ARM
                        && superstructure.selection().algaeScoreTarget()
                            == AlgaeScoreTarget.BARGE));
  }

  // ===== 完成条件与结束前的动作 =====

  // reef 取料：手臂有料且观测有效。确认 Algae 在手臂。
  private boolean getTookAlgae() {
    if (!superstructure.armTookPiece()) {
      return false;
    }
    superstructure.holdPiece(HeldPiece.ALGAE_ARM);
    superstructure.resetMaterialFeed();
    return true;
  }

  // 地面取料：松开 RT 或手臂有料时结束；手臂有料且观测有效时确认 Algae 在手臂。
  private boolean groundIntakeFinished() {
    if (superstructure.armTookPiece()) {
      superstructure.holdPiece(HeldPiece.ALGAE_ARM);
      superstructure.resetMaterialFeed();
    }
    return !superstructure.held(ActionKey.RT) || superstructure.arm().hasObject();
  }

  // 得分：RB 仍按住，手臂确认无料。清除归属。
  private boolean scoreReleasedAlgae() {
    if (!superstructure.held(ActionKey.RB) || !superstructure.clearingConfirmedArm()) {
      return false;
    }
    superstructure.releasePiece();
    return true;
  }
}
