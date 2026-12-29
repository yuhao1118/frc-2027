// Algae 的取料、清障与两条出料路线。所有状态与 Coral 共用同一根图。
// 只在设备确认取料时提交归属，松键和取消沿图退出。
package frc.robot.superstructure;

import frc.robot.subsystems.arm.Arm.PivotState;
import frc.robot.subsystems.arm.Arm.RollerState;
import frc.robot.subsystems.intake.Intake;
import frc.robot.superstructure.GameContext.AlgaePickupHeight;
import frc.robot.superstructure.GameContext.AlgaeScoreTarget;
import frc.robot.superstructure.GameContext.HeldPiece;
import frc.robot.superstructure.GameContext.Intent;
import frc.robot.superstructure.GameContext.Transfer;
import frc.robot.superstructure.Superstructure.Goals;
import java.util.List;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

final class AlgaeGraph {
  private final Superstructure root;
  private final GameContext game;
  State idle, rest;
  private State preGet,
      get,
      postGet,
      preGround,
      ground,
      exitGround,
      descore,
      preBarge,
      barge,
      preProcessor,
      processor;

  AlgaeGraph(Superstructure root, GameContext game) {
    this.root = root;
    this.game = game;
  }

  void addStates(StateMachine machine) {
    idle = machine.addState(root.rest("ALGAE_IDLE", this::resting));
    rest = machine.addState(root.rest("ALGAE_REST", this::resting));
    preGet =
        machine.addState(
            root.move(
                "ALGAE_PRE_GET",
                () ->
                    Goals.stowed(
                        algaeElevator(game.algaePickupHeight()),
                        PivotState.SAFE_INSIDE_ROBOT_ANGLE,
                        RollerState.IN)));
    get =
        machine.addState(
            root.move(
                "ALGAE_GET",
                () ->
                    new Goals(
                        getAlgaeElevator(game.algaePickupHeight()),
                        PivotState.GET_ALGAE,
                        RollerState.IN,
                        Intake.PivotState.UP,
                        Intake.RollerState.OFF,
                        Transfer.ALGAE_IN)));
    postGet =
        machine.addState(
            root.move(
                "ALGAE_POST_GET",
                () ->
                    Goals.stowed(
                        getAlgaeElevator(game.algaePickupHeight()),
                        PivotState.POST_ALGAE,
                        RollerState.ALGAE_IDLE)));
    preGround =
        machine.addState(
            root.move(
                "ALGAE_PRE_GROUND",
                () ->
                    new Goals(
                        SuperstructureConstants.PRE_HANDOFF,
                        PivotState.ALGAE_GROUND_PICKUP,
                        RollerState.OFF,
                        Intake.PivotState.DOWN,
                        Intake.RollerState.OFF,
                        Transfer.NONE)));
    ground =
        machine.addState(
            root.move(
                "ALGAE_GROUND",
                () ->
                    new Goals(
                        SuperstructureConstants.GROUND_ALGAE_INTAKE,
                        PivotState.ALGAE_GROUND_PICKUP,
                        RollerState.IN,
                        Intake.PivotState.DOWN,
                        Intake.RollerState.OFF,
                        Transfer.ALGAE_IN)));
    exitGround =
        machine.addState(
            root.move(
                "ALGAE_EXIT_GROUND",
                () ->
                    new Goals(
                        SuperstructureConstants.PRE_HANDOFF,
                        PivotState.EXIT_ALGAE_GROUND_PICKUP,
                        RollerState.ALGAE_IDLE,
                        Intake.PivotState.DOWN,
                        Intake.RollerState.OFF,
                        Transfer.NONE)));
    descore =
        machine.addState(
            root.move(
                "ALGAE_DESCORE",
                () ->
                    Goals.stowed(
                        getAlgaeElevator(game.algaePickupHeight()),
                        PivotState.DESCORE_ALGAE,
                        RollerState.DESCORE)));
    preBarge =
        machine.addState(
            root.move(
                "ALGAE_PRE_BARGE",
                () ->
                    Goals.stowed(
                        SuperstructureConstants.BARGE,
                        PivotState.PRE_BARGE,
                        RollerState.ALGAE_IDLE)));
    barge =
        machine.addState(
            root.move(
                "ALGAE_SCORE_BARGE",
                () ->
                    new Goals(
                        SuperstructureConstants.BARGE,
                        PivotState.BARGE_SCORE,
                        RollerState.OUT,
                        Intake.PivotState.UP,
                        Intake.RollerState.OFF,
                        Transfer.ALGAE_OUT)));
    preProcessor =
        machine.addState(
            root.move(
                "ALGAE_PRE_PROCESSOR",
                () ->
                    Goals.stowed(
                        SuperstructureConstants.PROCESSOR,
                        PivotState.PROCESSOR,
                        RollerState.ALGAE_IDLE)));
    processor =
        machine.addState(
            root.move(
                "ALGAE_SCORE_PROCESSOR",
                () ->
                    new Goals(
                        SuperstructureConstants.PROCESSOR,
                        PivotState.PROCESSOR,
                        RollerState.SLOW_OUT,
                        Intake.PivotState.UP,
                        Intake.RollerState.OFF,
                        Transfer.ALGAE_OUT)));
  }

  List<State> actions() {
    return List.of(
        preGet,
        get,
        postGet,
        preGround,
        ground,
        exitGround,
        descore,
        preBarge,
        barge,
        preProcessor,
        processor);
  }

  private Goals resting() {
    return Goals.stowed(
        SuperstructureConstants.ALGAE_REST, PivotState.ALGAE_UP, RollerState.ALGAE_IDLE);
  }

  void transitions() {
    idle.switchTo(preGround).when(() -> canCollect() && game.wants(Intent.GROUND_PICKUP));
    idle.switchTo(preGet).when(() -> canCollect() && game.wants(Intent.REEF_PICKUP));
    idle.switchTo(descore).when(() -> canCollect() && game.wants(Intent.REMOVE_ALGAE));
    descore.switchTo(root::idle).when(() -> !game.wants(Intent.REMOVE_ALGAE));
    preGet.switchTo(root::idle).when(() -> !game.wants(Intent.REEF_PICKUP));
    preGet.switchTo(get).when(root::ready);
    get.switchTo(root::idle).when(() -> !game.wants(Intent.REEF_PICKUP) && !game.arm.hasObject());
    get.switchTo(postGet).when(game.arm::hasPiece);
    postGet.onEnter(() -> game.confirm(HeldPiece.ALGAE_ARM));
    postGet.switchTo(root::idle).when(() -> !game.wants(Intent.REEF_PICKUP) || root.ready());
    postGet.onExit(game::markActionCompleted);
    preGround.switchTo(root::idle).when(() -> !game.wants(Intent.GROUND_PICKUP));
    preGround.switchTo(ground).when(root::ready);
    ground
        .switchTo(exitGround)
        .when(() -> !game.wants(Intent.GROUND_PICKUP) || game.arm.hasPiece());
    ground.onExit(
        () -> {
          if (game.arm.hasPiece()) {
            game.confirm(HeldPiece.ALGAE_ARM);
          }
        });
    exitGround.switchTo(root::idle).when(() -> !game.wants(Intent.GROUND_PICKUP) || root.ready());
    exitGround.onExit(game::markActionCompleted);

    rest.switchTo(preBarge).when(() -> scoreAt(AlgaeScoreTarget.BARGE));
    rest.switchTo(preProcessor).when(() -> scoreAt(AlgaeScoreTarget.PROCESSOR));
    scoring(preBarge, barge);
    scoring(preProcessor, processor);
  }

  private void scoring(State prepare, State score) {
    prepare.switchTo(root::idle).when(() -> !game.wants(Intent.PREPARE_SCORE));
    prepare.switchTo(score).when(() -> game.wants(Intent.CONFIRM_SCORE) && root.ready());
    score
        .switchTo(root::idle)
        .when(() -> !game.wants(Intent.CONFIRM_SCORE) || game.heldPiece() == HeldPiece.NONE);
    score.onExit(
        () -> {
          if (game.heldPiece() == HeldPiece.NONE) {
            game.markActionCompleted();
          }
        });
  }

  private boolean canCollect() {
    return game.acceptsActions() && game.heldPiece() == HeldPiece.NONE;
  }

  private boolean scoreAt(AlgaeScoreTarget target) {
    return game.acceptsActions()
        && game.wants(Intent.PREPARE_SCORE)
        && game.heldPiece() == HeldPiece.ALGAE_ARM
        && game.algaeScoreTarget() == target;
  }

  private static double algaeElevator(AlgaePickupHeight height) {
    if (height == AlgaePickupHeight.LOW) {
      return SuperstructureConstants.LOW_ALGAE;
    }
    return SuperstructureConstants.HIGH_ALGAE;
  }

  // 取料和清障用所选高度之外的另一个：先到高的再降到低的，或者相反。
  private static double getAlgaeElevator(AlgaePickupHeight height) {
    if (height == AlgaePickupHeight.LOW) {
      return SuperstructureConstants.HIGH_ALGAE;
    }
    return SuperstructureConstants.LOW_ALGAE;
  }
}
