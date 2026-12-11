// Algae 模式的流程：登记 Algae 的 13 个状态，每个状态的转移与完成条件写在一起。
// 机构目标来自状态表 SuperstructureState；这里只决定何时转移、何时完成。
package frc.robot.superstructure;

import frc.robot.superstructure.GameContext.AlgaeScoreTarget;
import frc.robot.superstructure.GameContext.HeldPiece;
import frc.robot.superstructure.Superstructure.ActionKey;
import frc.robot.superstructure.Superstructure.StageKind;
import frc.robot.superstructure.SuperstructureState.SystemState;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** Algae 模式的流程：状态表、每个状态的转移与完成条件。 */
final class AlgaeGraph {
  private final Superstructure host;

  // 没有完成条件的状态：只靠转移离开。
  private static final BooleanSupplier NEVER_COMPLETES = () -> false;

  AlgaeGraph(Superstructure host) {
    this.host = host;
  }

  // ===== 第一部分：状态表 =====

  /** 登记 Algae 的状态。完成条件成立时结束命令，结束前完成转入动作。 */
  void addStates(StateMachine machine) {
    host.stage(machine, SystemState.ALGAE_IDLE, StageKind.IDLE, ActionKey.NONE, host::idleOutdated);
    host.stage(
        machine,
        SystemState.ALGAE_PRE_GET,
        StageKind.ACTION,
        ActionKey.Y,
        () -> host.heldAndReady(ActionKey.Y));
    host.stage(machine, SystemState.ALGAE_GET, StageKind.ACTION, ActionKey.Y, this::getTookAlgae);
    host.stage(
        machine,
        SystemState.ALGAE_POST_GET,
        StageKind.ACTION,
        ActionKey.Y,
        () -> host.heldAndReady(ActionKey.Y));
    host.stage(machine, SystemState.ALGAE_REST, StageKind.IDLE, ActionKey.NONE, host::idleOutdated);
    host.stage(
        machine,
        SystemState.ALGAE_PRE_GROUND,
        StageKind.ACTION,
        ActionKey.RT,
        () -> host.held(ActionKey.RT) && host.intake().isDownAndStable());
    host.stage(
        machine,
        SystemState.ALGAE_GROUND,
        StageKind.ACTION,
        ActionKey.RT,
        this::groundIntakeFinished);
    host.stage(
        machine,
        SystemState.ALGAE_EXIT_GROUND,
        StageKind.ACTION,
        ActionKey.RT,
        () -> host.heldAndReady(ActionKey.RT));
    host.stage(machine, SystemState.ALGAE_DESCORE, StageKind.ACTION, ActionKey.A, NEVER_COMPLETES);
    host.stage(
        machine, SystemState.ALGAE_PRE_BARGE, StageKind.ACTION, ActionKey.LT, NEVER_COMPLETES);
    host.stage(
        machine,
        SystemState.ALGAE_SCORE_BARGE,
        StageKind.ACTION,
        ActionKey.RB,
        this::scoreReleasedAlgae);
    host.stage(
        machine, SystemState.ALGAE_PRE_PROCESSOR, StageKind.ACTION, ActionKey.LT, NEVER_COMPLETES);
    host.stage(
        machine,
        SystemState.ALGAE_SCORE_PROCESSOR,
        StageKind.ACTION,
        ActionKey.RB,
        this::scoreReleasedAlgae);
  }

  // ===== 第二部分：每个状态的转移与完成条件 =====

  /** 声明转移。每个状态先写松开动作键的出口，再写推进条件。 */
  void declareTransitions() {
    declareIdleRequests();
    declarePreGet();
    declareGet();
    declarePostGet();
    declarePreGround();
    declareGround();
    declareExitGround();
    declareDescore();
    declarePreBarge();
    declareScoreBarge();
    declarePreProcessor();
    declareScoreProcessor();
  }

  // 空载时 RT、Y、A 依次判定取料和清障；持 Algae 时按 LT 准备得分，目标决定去 Barge 还是 Processor。
  private void declareIdleRequests() {
    State idle = host.stageState(SystemState.ALGAE_IDLE);
    idle.switchTo(host.stageState(SystemState.ALGAE_PRE_GROUND))
        .when(host.request(() -> host.held(ActionKey.RT) && host.heldPiece() == HeldPiece.NONE));
    idle.switchTo(host.stageState(SystemState.ALGAE_PRE_GET))
        .when(host.request(() -> host.held(ActionKey.Y) && host.heldPiece() == HeldPiece.NONE));
    idle.switchTo(host.stageState(SystemState.ALGAE_DESCORE))
        .when(host.request(() -> host.held(ActionKey.A) && host.heldPiece() == HeldPiece.NONE));
    declareScoringRequests(idle);
    idle.switchTo(host.idleState()).whenComplete();

    // 持 Algae 的待机：按 LT 准备得分。
    State rest = host.stageState(SystemState.ALGAE_REST);
    declareScoringRequests(rest);
    rest.switchTo(host.idleState()).whenComplete();
  }

  private void declareScoringRequests(State state) {
    state
        .switchTo(host.stageState(SystemState.ALGAE_PRE_PROCESSOR))
        .when(
            host.request(
                () ->
                    host.held(ActionKey.LT)
                        && host.heldPiece() == HeldPiece.ALGAE_ARM
                        && host.game().algaeScoreTarget() == AlgaeScoreTarget.PROCESSOR));
    state
        .switchTo(host.stageState(SystemState.ALGAE_PRE_BARGE))
        .when(
            host.request(
                () ->
                    host.held(ActionKey.LT)
                        && host.heldPiece() == HeldPiece.ALGAE_ARM
                        && host.game().algaeScoreTarget() == AlgaeScoreTarget.BARGE));
  }

  private void declarePreGet() {
    State preGet = host.stageState(SystemState.ALGAE_PRE_GET);
    preGet.switchTo(host.idleState()).when(host.keyReleased(ActionKey.Y));
    preGet.switchTo(host.stageState(SystemState.ALGAE_GET)).whenComplete();
  }

  // 取料：松开 Y 且手臂无料才回等待状态；手臂已有料时等到观测有效，带着料去 POST_GET。
  private void declareGet() {
    State get = host.stageState(SystemState.ALGAE_GET);
    get.switchTo(host.idleState())
        .when(host.onKey(() -> !host.held(ActionKey.Y) && !host.arm().hasObject()));
    get.switchTo(host.stageState(SystemState.ALGAE_POST_GET)).whenComplete();
  }

  // 完成条件：手臂确认有料。确认 Algae 在手臂。
  private boolean getTookAlgae() {
    if (!host.arm().hasPiece()) {
      return false;
    }
    host.confirmPiece(HeldPiece.ALGAE_ARM);
    return true;
  }

  private void declarePostGet() {
    State postGet = host.stageState(SystemState.ALGAE_POST_GET);
    postGet.switchTo(host.idleState()).when(host.keyReleased(ActionKey.Y));
    postGet.switchTo(host.idleState()).whenComplete();
  }

  private void declarePreGround() {
    State preGround = host.stageState(SystemState.ALGAE_PRE_GROUND);
    preGround.switchTo(host.idleState()).when(host.keyReleased(ActionKey.RT));
    preGround.switchTo(host.stageState(SystemState.ALGAE_GROUND)).whenComplete();
  }

  // 地面取料：松开 RT 或手臂有料都去 EXIT_GROUND，由完成条件统一处理。
  private void declareGround() {
    host.stageState(SystemState.ALGAE_GROUND)
        .switchTo(host.stageState(SystemState.ALGAE_EXIT_GROUND))
        .whenComplete();
  }

  // 完成条件（地面取料）：松开 RT 或手臂有料时结束；手臂确认有料时确认 Algae 在手臂。
  private boolean groundIntakeFinished() {
    if (host.arm().hasPiece()) {
      host.confirmPiece(HeldPiece.ALGAE_ARM);
    }
    return !host.held(ActionKey.RT) || host.arm().hasObject();
  }

  private void declareExitGround() {
    State exitGround = host.stageState(SystemState.ALGAE_EXIT_GROUND);
    exitGround.switchTo(host.idleState()).when(host.keyReleased(ActionKey.RT));
    exitGround.switchTo(host.idleState()).whenComplete();
  }

  private void declareDescore() {
    host.stageState(SystemState.ALGAE_DESCORE)
        .switchTo(host.idleState())
        .when(host.keyReleased(ActionKey.A));
  }

  private void declarePreBarge() {
    State preBarge = host.stageState(SystemState.ALGAE_PRE_BARGE);
    preBarge.switchTo(host.idleState()).when(host.keyReleased(ActionKey.LT));
    preBarge
        .switchTo(host.stageState(SystemState.ALGAE_SCORE_BARGE))
        .when(host.onKey(() -> host.held(ActionKey.RB) && host.ready()));
  }

  private void declareScoreBarge() {
    State scoreBarge = host.stageState(SystemState.ALGAE_SCORE_BARGE);
    scoreBarge.switchTo(host.idleState()).when(host.keyReleased(ActionKey.RB));
    scoreBarge.switchTo(host.idleState()).whenComplete();
  }

  // 完成条件（得分）：RB 仍按住，手臂确认无料。清除持料归属。
  private boolean scoreReleasedAlgae() {
    if (!host.held(ActionKey.RB) || !host.arm().pieceCleared()) {
      return false;
    }
    host.releasePiece();
    return true;
  }

  private void declarePreProcessor() {
    State preProcessor = host.stageState(SystemState.ALGAE_PRE_PROCESSOR);
    preProcessor.switchTo(host.idleState()).when(host.keyReleased(ActionKey.LT));
    preProcessor
        .switchTo(host.stageState(SystemState.ALGAE_SCORE_PROCESSOR))
        .when(host.onKey(() -> host.held(ActionKey.RB) && host.ready()));
  }

  private void declareScoreProcessor() {
    State scoreProcessor = host.stageState(SystemState.ALGAE_SCORE_PROCESSOR);
    scoreProcessor.switchTo(host.idleState()).when(host.keyReleased(ActionKey.RB));
    scoreProcessor.switchTo(host.idleState()).whenComplete();
  }
}
