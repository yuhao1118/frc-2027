// Coral 的取料、双向交接、得分和切侧，直接声明在同一张 WPILib 根图上。
// Reef 只在得分链开始时锁侧。链中失去确认时暂停，恢复后不因车身朝向改变而跳侧。
package frc.robot.superstructure;

import frc.robot.field.ReefGeometry.ReefContext;
import frc.robot.field.ReefGeometry.ReefSide;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.Arm.PivotState;
import frc.robot.subsystems.arm.Arm.RollerState;
import frc.robot.subsystems.intake.Intake;
import frc.robot.superstructure.GameContext.CoralLevel;
import frc.robot.superstructure.GameContext.HeldPiece;
import frc.robot.superstructure.GameContext.Intent;
import frc.robot.superstructure.GameContext.Transfer;
import frc.robot.superstructure.Superstructure.Goals;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;
import org.wpilib.math.util.MathUtil;

final class CoralGraph {
  private final Superstructure root;
  private final GameContext game;
  State idle, firstSide;
  private State ground,
      preHandoff,
      handoff,
      armSource,
      source,
      preTransfer,
      reverse,
      preTrough,
      trough;
  private State prepare, start, place, after, vertical, otherSide;
  private ReefSide locked = ReefSide.NEITHER;
  private ReefContext reef = ReefContext.invalid();
  private boolean scoring;
  private boolean clamp;
  private boolean finishing;
  private boolean placing;

  CoralGraph(Superstructure root, GameContext game) {
    this.root = root;
    this.game = game;
  }

  void addStates(StateMachine machine) {
    idle = machine.addState(root.rest("CORAL_IDLE", this::idleTargets));
    ground =
        machine.addState(
            root.move(
                "CORAL_GROUND_INTAKE",
                () ->
                    new Goals(
                        SuperstructureConstants.PRE_HANDOFF,
                        PivotState.DOWN,
                        RollerState.IDLE,
                        Intake.PivotState.DOWN,
                        Intake.RollerState.IN,
                        Transfer.INTAKE)));
    preHandoff = machine.addState(root.move("CORAL_PRE_HANDOFF", this::lineUp));
    handoff =
        machine.addState(
            root.move(
                "CORAL_HANDOFF",
                () ->
                    new Goals(
                        SuperstructureConstants.HANDOFF,
                        PivotState.DOWN,
                        RollerState.IN,
                        Intake.PivotState.UP,
                        Intake.RollerState.OUT,
                        Transfer.HANDOFF)));
    armSource =
        machine.addState(
            root.move(
                "CORAL_ARM_SOURCE",
                () ->
                    new Goals(
                        SuperstructureConstants.DOWN,
                        PivotState.UP,
                        RollerState.IN,
                        Intake.PivotState.UP,
                        Intake.RollerState.OFF,
                        Transfer.ARM_SOURCE)));
    source =
        machine.addState(
            root.move(
                "CORAL_SOURCE_INTAKE",
                () ->
                    new Goals(
                        SuperstructureConstants.SOURCE_INTAKE,
                        PivotState.DOWN,
                        RollerState.IDLE,
                        Intake.PivotState.UP,
                        Intake.RollerState.IN,
                        Transfer.INTAKE)));
    preTransfer = machine.addState(root.move("CORAL_PRE_TRANSFER", this::lineUp));
    reverse =
        machine.addState(
            root.move(
                "CORAL_REVERSE_HANDOFF",
                () ->
                    new Goals(
                        SuperstructureConstants.PRE_HANDOFF,
                        PivotState.DOWN,
                        RollerState.OUT,
                        Intake.PivotState.UP,
                        Intake.RollerState.IN,
                        Transfer.REVERSE)));
    preTrough =
        machine.addState(
            root.move(
                "CORAL_PRE_TROUGH",
                () ->
                    new Goals(
                        SuperstructureConstants.TROUGH,
                        PivotState.DOWN,
                        RollerState.IDLE,
                        Intake.PivotState.TROUGH,
                        Intake.RollerState.OFF,
                        Transfer.NONE)));
    trough =
        machine.addState(
            root.move(
                "CORAL_TROUGH",
                () ->
                    new Goals(
                        SuperstructureConstants.TROUGH,
                        PivotState.DOWN,
                        RollerState.IDLE,
                        Intake.PivotState.TROUGH,
                        Intake.RollerState.TROUGH_OUT,
                        Transfer.TROUGH)));

    prepare =
        machine.addState(
            root.score(
                "CORAL_PREPARE_SCORE",
                () ->
                    Goals.stowed(
                        coralElevator(game.coralLevel()),
                        PivotState.ABOVE_SCORE_CORAL,
                        RollerState.IDLE)));
    start =
        machine.addState(
            root.score(
                "CORAL_START_SCORE",
                () ->
                    Goals.stowed(
                        coralElevator(game.coralLevel()),
                        startScorePivot(game.coralLevel()),
                        RollerState.SLOW_IDLE)));
    place =
        machine.addState(
            root.score(
                "CORAL_PLACE_SCORE",
                () -> {
                  placing = true;
                  var level = game.coralLevel();
                  return new Goals(
                      placeScoreElevator(level),
                      placeScorePivot(level),
                      RollerState.SLOW_OUT,
                      Intake.PivotState.UP,
                      Intake.RollerState.OFF,
                      Transfer.CORAL_OUT);
                }));
    after =
        machine.addState(
            root.score(
                "CORAL_AFTER_SCORE",
                () -> {
                  finishing = true;
                  var level = game.coralLevel();
                  return new Goals(
                      afterScoreElevator(level),
                      afterScorePivot(level),
                      afterScoreRoller(level),
                      Intake.PivotState.UP,
                      Intake.RollerState.OFF,
                      Transfer.CORAL_OUT);
                }));

    firstSide = machine.addState(root.move("SIDE_CHANGE", this::safeSide));
    vertical =
        machine.addState(
            root.move(
                "SIDE_UP",
                () ->
                    Goals.stowed(
                        SuperstructureConstants.PRE_HANDOFF, PivotState.UP, RollerState.OFF)));
    otherSide = machine.addState(root.move("SIDE_FINISH", this::safeSide));
  }

  List<State> actions() {
    return List.of(
        ground,
        preHandoff,
        handoff,
        armSource,
        source,
        preTransfer,
        reverse,
        preTrough,
        trough,
        prepare,
        start,
        place,
        after,
        firstSide,
        vertical,
        otherSide);
  }

  List<State> changeSideStates() {
    return List.of(firstSide, vertical, otherSide);
  }

  private Goals idleTargets() {
    if (root.startup()) {
      return Goals.stowed(SuperstructureConstants.DOWN, PivotState.UP, RollerState.IDLE);
    }
    return Goals.stowed(SuperstructureConstants.PRE_HANDOFF, PivotState.DOWN, RollerState.IDLE);
  }

  private Goals lineUp() {
    return Goals.stowed(SuperstructureConstants.HANDOFF, PivotState.DOWN, RollerState.IDLE);
  }

  private Goals safeSide() {
    return Goals.stowed(
        SuperstructureConstants.PRE_HANDOFF, PivotState.SAFE_INSIDE_ROBOT_ANGLE, RollerState.OFF);
  }

  void transitions() {
    idle.switchTo(ground).when(() -> canCollect() && game.wants(Intent.GROUND_PICKUP));
    idle.switchTo(armSource).when(() -> canCollect() && game.wants(Intent.ARM_SOURCE));
    idle.switchTo(source).when(() -> canCollect() && game.wants(Intent.INTAKE_SOURCE));
    idle.switchTo(preTrough).when(() -> scoreFrom(HeldPiece.CORAL_INTAKE) && levelOne());
    idle.switchTo(preTransfer).when(() -> scoreFrom(HeldPiece.CORAL_INTAKE) && !levelOne());
    idle.switchTo(reverse).when(() -> scoreFrom(HeldPiece.CORAL_ARM) && levelOne());
    idle.switchTo(prepare).when(() -> scoreFrom(HeldPiece.CORAL_ARM) && !levelOne());

    // 挡光后允许松开取料键。在翻转到底并且稳定之前不提交归属。
    ground.switchTo(idle).when(() -> !game.wants(Intent.GROUND_PICKUP) && !game.intake.hasPiece());
    ground.switchTo(preHandoff).when(() -> game.intake.isDownAndStable() && game.intake.hasPiece());
    preHandoff.onEnter(() -> game.confirm(HeldPiece.CORAL_INTAKE));
    preHandoff.switchTo(handoff).when(root::ready);
    source.switchTo(idle).when(() -> !game.wants(Intent.INTAKE_SOURCE) && !game.intake.hasPiece());
    source.switchTo(preTransfer).when(game.intake::hasPiece);
    preTransfer.onEnter(() -> game.confirm(HeldPiece.CORAL_INTAKE));
    preTransfer.switchTo(handoff).when(root::ready);
    handoff
        .switchTo(prepare)
        .when(() -> received() && game.wants(Intent.PREPARE_SCORE) && !levelOne());
    handoff.switchTo(idle).when(this::received);
    handoff.onExit(
        () -> {
          if (received()) {
            game.confirm(HeldPiece.CORAL_ARM);
            if (!game.wants(Intent.PREPARE_SCORE) || levelOne()) {
              game.markActionCompleted();
            }
          }
        });

    armSource.switchTo(idle).when(() -> !game.wants(Intent.ARM_SOURCE) || game.arm.hasPiece());
    armSource.onExit(
        () -> {
          if (game.wants(Intent.ARM_SOURCE) && game.arm.hasPiece()) {
            game.confirm(HeldPiece.CORAL_ARM);
            game.markActionCompleted();
          }
        });
    reverse.switchTo(idle).when(() -> !game.wants(Intent.PREPARE_SCORE));
    reverse.switchTo(preTrough).when(game.intake::hasPiece);
    reverse.onExit(
        () -> {
          if (game.wants(Intent.PREPARE_SCORE) && game.intake.hasPiece()) {
            game.confirm(HeldPiece.CORAL_INTAKE);
          }
        });
    preTrough.switchTo(idle).when(() -> !game.wants(Intent.PREPARE_SCORE));
    preTrough.switchTo(trough).when(() -> game.wants(Intent.CONFIRM_SCORE) && root.ready());
    trough
        .switchTo(idle)
        .when(() -> !game.wants(Intent.CONFIRM_SCORE) || game.intake.pieceCleared());
    trough.onExit(
        () -> {
          if (game.wants(Intent.CONFIRM_SCORE) && game.intake.pieceCleared()) {
            game.clearHeldPiece();
            game.markActionCompleted();
          }
        });

    prepare.switchTo(idle).when(() -> !game.wants(Intent.PREPARE_SCORE));
    prepare.switchTo(start).when(() -> game.wants(Intent.CONFIRM_SCORE) && root.ready());
    start.switchTo(idle).when(() -> !game.wants(Intent.CONFIRM_SCORE));
    start.switchTo(place).when(root::ready);
    place.switchTo(idle).when(() -> !game.wants(Intent.CONFIRM_SCORE));
    place
        .switchTo(after)
        .when(
            () ->
                root.ready()
                    && (game.coralLevel() == CoralLevel.L4 || reef.atSafePlacementDistance()));
    after
        .switchTo(idle)
        .when(
            () ->
                !game.wants(Intent.CONFIRM_SCORE)
                    || (root.ready() && game.heldPiece() == HeldPiece.NONE));
    after.onExit(
        () -> {
          if (game.heldPiece() == HeldPiece.NONE) {
            game.markActionCompleted();
          }
        });

    firstSide.switchTo(vertical).when(root::ready);
    vertical.switchTo(otherSide).when(root::ready);
    otherSide.onEnter(
        () -> {
          if (game.side() == Arm.Side.LEFT) {
            game.commitSide(Arm.Side.RIGHT);
          } else {
            game.commitSide(Arm.Side.LEFT);
          }
        });
    otherSide.switchTo(root::idle).when(root::ready);
    otherSide.onExit(game::markActionCompleted);
  }

  private boolean canCollect() {
    return game.acceptsActions() && game.heldPiece() == HeldPiece.NONE;
  }

  private boolean scoreFrom(HeldPiece held) {
    return game.acceptsActions() && game.wants(Intent.PREPARE_SCORE) && game.heldPiece() == held;
  }

  private boolean levelOne() {
    return game.coralLevel() == CoralLevel.L1;
  }

  private boolean received() {
    return root.ready() && game.arm.hasPiece();
  }

  boolean feedingAllowed(boolean ready) {
    return finishing || ready;
  }

  ReefSide locked() {
    return locked;
  }

  void begin(boolean score) {
    scoring = score;
    placing = false;
    finishing = false;
    if (!score) {
      locked = ReefSide.NEITHER;
    }
  }

  boolean waitForReef(boolean idle, double angle) {
    reef = game.reef.get();
    boolean valid = reef.allianceKnown() && reef.localizationValid();
    if (scoring && locked == ReefSide.NEITHER && valid) {
      if (game.consumeManualSideOverride()) {
        locked = ReefSide.LEFT;
        if (game.side() == Arm.Side.RIGHT) {
          locked = ReefSide.RIGHT;
        }
      } else if (reef.sideCloserToReef() != ReefSide.NEITHER) {
        locked = reef.sideCloserToReef();
        if (locked == ReefSide.LEFT) {
          game.setSideAuto(Arm.Side.LEFT);
        } else {
          game.setSideAuto(Arm.Side.RIGHT);
        }
      }
      if (locked != ReefSide.NEITHER) {
        clamp = true;
      }
    }
    if (clamp
        && idle
        && valid
        && (Math.abs(MathUtil.angleModulus(angle)) < Math.PI / 2 || reef.atSafeReefDistance())) {
      clamp = false;
    }
    String reason = "None";
    if (scoring || clamp) {
      if (!reef.allianceKnown()) {
        reason = "AllianceUnknown";
      } else if (!reef.localizationValid()) {
        reason = "LocalizationInvalid";
      } else if (scoring && locked == ReefSide.NEITHER) {
        reason = "SideIndeterminate";
      } else if (placing && game.coralLevel() != CoralLevel.L4 && !reef.atSafePlacementDistance()) {
        reason = "PlacementDistance";
      }
    }
    Logger.recordOutput("Superstructure/Reef/WaitingReason", reason);
    Logger.recordOutput("Superstructure/Reef/SideCloserToReef", reef.sideCloserToReef().name());
    Logger.recordOutput("Superstructure/Reef/LockedReefSide", locked.name());
    Logger.recordOutput("Superstructure/Reef/AllianceKnown", reef.allianceKnown());
    Logger.recordOutput("Superstructure/Reef/LocalizationValid", reef.localizationValid());
    Logger.recordOutput("Superstructure/Reef/ReefClampActive", clamp);
    return ((scoring || clamp) && !valid) || (scoring && locked == ReefSide.NEITHER);
  }

  double limit(double target, double measured) {
    double result = MechanismKinematics.clampReefProximity(target, measured, reef, clamp);
    if (Math.abs(result - target) > 1e-6) {
      Logger.recordOutput("Superstructure/Reef/WaitingReason", "ReefClearance");
    }
    return result;
  }

  private static double coralElevator(CoralLevel level) {
    return switch (level) {
      case L2 -> SuperstructureConstants.L2;
      case L3 -> SuperstructureConstants.L3;
      case L4 -> SuperstructureConstants.L4;
      case L1 -> SuperstructureConstants.TROUGH;
    };
  }

  private static Arm.PivotState startScorePivot(CoralLevel level) {
    if (level == CoralLevel.L4) {
      return Arm.PivotState.L4_SCORE_CORAL;
    }
    return Arm.PivotState.SCORE_CORAL;
  }

  private static double placeScoreElevator(CoralLevel level) {
    return switch (level) {
      case L2 -> SuperstructureConstants.SCORE_L2;
      case L3 -> SuperstructureConstants.SCORE_L3;
      case L4 -> SuperstructureConstants.SCORE_L4;
      case L1 -> SuperstructureConstants.TROUGH;
    };
  }

  private static Arm.PivotState placeScorePivot(CoralLevel level) {
    if (level == CoralLevel.L4) {
      return Arm.PivotState.L4_FINISH_SCORE_CORAL;
    }
    return Arm.PivotState.FINISH_SCORE_CORAL;
  }

  private static double afterScoreElevator(CoralLevel level) {
    return switch (level) {
      case L2 -> SuperstructureConstants.POST_L2;
      case L3 -> SuperstructureConstants.POST_L3;
      case L4 -> SuperstructureConstants.PRE_HANDOFF;
      case L1 -> SuperstructureConstants.TROUGH;
    };
  }

  private static Arm.PivotState afterScorePivot(CoralLevel level) {
    return switch (level) {
      case L2, L3 -> Arm.PivotState.UP;
      case L4, L1 -> Arm.PivotState.DOWN;
    };
  }

  private static Arm.RollerState afterScoreRoller(CoralLevel level) {
    // L4：准备转运高度、手臂向下、慢速出料；L3：得分后高度、手臂向上、慢速出料；L2：得分后高度、手臂向上、快速出料。
    return switch (level) {
      case L2 -> Arm.RollerState.OUT;
      case L3, L4 -> Arm.RollerState.SLOW_OUT;
      case L1 -> Arm.RollerState.IDLE;
    };
  }
}
