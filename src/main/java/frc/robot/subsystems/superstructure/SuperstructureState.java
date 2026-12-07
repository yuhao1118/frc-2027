// Superstructure 状态枚举：WantedState（驾驶员意图）+ SystemState（执行状态机）+ 选择枚举。
// SystemState 每项的机构目标由 resolveTargets 解析（按 coralLevel/algaePickupHeight 参数化）。
package frc.robot.subsystems.superstructure;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.intake.Intake;

/** 高层请求与执行状态枚举。 */
public final class SuperstructureState {
  /** 驾驶员意图（由按钮组合解析）。 */
  public enum WantedState {
    STOW,
    GROUND_INTAKE_CORAL,
    ARM_SOURCE_CORAL,
    SOURCE_INTAKE_CORAL,
    PREPARE_SCORE_CORAL,
    SCORE_CORAL,
    REVERSE_HANDOFF_CORAL,
    PREPARE_TROUGH,
    SCORE_TROUGH,
    GET_ALGAE,
    GROUND_INTAKE_ALGAE,
    DESCORE_ALGAE,
    PREPARE_BARGE,
    SCORE_BARGE,
    PREPARE_PROCESSOR,
    SCORE_PROCESSOR,
    SIDE_CHANGE,
    CANCEL
  }

  /** 执行状态机：每项目标由 resolveTargets 解析。 */
  public enum SystemState {
    CORAL_IDLE,
    CORAL_GROUND_INTAKE,
    CORAL_PRE_HANDOFF,
    CORAL_HANDOFF,
    CORAL_ARM_SOURCE,
    CORAL_SOURCE_INTAKE,
    CORAL_PRE_TRANSFER,
    CORAL_REVERSE_HANDOFF,
    CORAL_PRE_TROUGH,
    CORAL_TROUGH,
    CORAL_PREPARE_SCORE,
    CORAL_START_SCORE,
    CORAL_PLACE_SCORE,
    CORAL_AFTER_SCORE,
    SIDE_CHANGE,
    ALGAE_IDLE,
    ALGAE_PRE_GET,
    ALGAE_GET,
    ALGAE_POST_GET,
    ALGAE_REST,
    ALGAE_PRE_GROUND,
    ALGAE_GROUND,
    ALGAE_EXIT_GROUND,
    ALGAE_DESCORE,
    ALGAE_PRE_BARGE,
    ALGAE_SCORE_BARGE,
    ALGAE_PRE_PROCESSOR,
    ALGAE_SCORE_PROCESSOR,
    CANCEL,
    FAULT_LATCHED
  }

  /** 操作模式。 */
  public enum Mode {
    CORAL,
    ALGAE
  }

  /** arm 侧别（与 Arm.Side 同语义，独立枚举避免跨包耦合）。 */
  public enum ArmSide {
    LEFT,
    RIGHT;

    public Arm.Side toArmSide() {
      if (this == LEFT) {
        return Arm.Side.LEFT;
      }
      return Arm.Side.RIGHT;
    }
  }

  /** Coral 得分高度。 */
  public enum CoralLevel {
    L1,
    L2,
    L3,
    L4
  }

  /** Algae 取料高度（手选，非自动）。 */
  public enum AlgaePickupHeight {
    LOW,
    HIGH
  }

  /** Algae 得分目标。 */
  public enum AlgaeScoreTarget {
    BARGE,
    PROCESSOR
  }

  /** 机构目标快照：某 SystemState 对应的 requested 目标。 */
  public record StageTargets(
      double elevatorMeters,
      Arm.PivotState armPivot,
      Arm.RollerState armRoller,
      Intake.PivotState intakePivot,
      Intake.RollerState intakeRoller) {
    public static StageTargets of(
        double elevatorMeters,
        Arm.PivotState armPivot,
        Arm.RollerState armRoller,
        Intake.PivotState intakePivot,
        Intake.RollerState intakeRoller) {
      return new StageTargets(elevatorMeters, armPivot, armRoller, intakePivot, intakeRoller);
    }
  }

  /** 按 SystemState + 选择参数解析机构目标。L2/L3/L4 参数化共用同一组 stage。 */
  public static StageTargets resolveTargets(
      SystemState state, CoralLevel coralLevel, AlgaePickupHeight algaeHeight) {
    return switch (state) {
      case CORAL_IDLE ->
          StageTargets.of(
              ElevatorConfig.PRE_HANDOFF,
              Arm.PivotState.DOWN,
              Arm.RollerState.IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case CORAL_GROUND_INTAKE ->
          StageTargets.of(
              ElevatorConfig.PRE_HANDOFF,
              Arm.PivotState.DOWN,
              Arm.RollerState.IDLE,
              Intake.PivotState.DOWN,
              Intake.RollerState.IN);
      case CORAL_PRE_HANDOFF, CORAL_PRE_TRANSFER ->
          StageTargets.of(
              ElevatorConfig.HANDOFF,
              Arm.PivotState.DOWN,
              Arm.RollerState.IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case CORAL_HANDOFF ->
          StageTargets.of(
              ElevatorConfig.HANDOFF,
              Arm.PivotState.DOWN,
              Arm.RollerState.IN,
              Intake.PivotState.UP,
              Intake.RollerState.OUT);
      case CORAL_ARM_SOURCE ->
          StageTargets.of(
              ElevatorConfig.DOWN,
              Arm.PivotState.UP,
              Arm.RollerState.IN,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case CORAL_SOURCE_INTAKE ->
          StageTargets.of(
              ElevatorConfig.SOURCE_INTAKE,
              Arm.PivotState.DOWN,
              Arm.RollerState.IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.IN);
      case CORAL_REVERSE_HANDOFF ->
          StageTargets.of(
              ElevatorConfig.PRE_HANDOFF,
              Arm.PivotState.DOWN,
              Arm.RollerState.OUT,
              Intake.PivotState.UP,
              Intake.RollerState.IN);
      case CORAL_PRE_TROUGH ->
          StageTargets.of(
              ElevatorConfig.TROUGH,
              Arm.PivotState.DOWN,
              Arm.RollerState.IDLE,
              Intake.PivotState.TROUGH,
              Intake.RollerState.OFF);
      case CORAL_TROUGH ->
          StageTargets.of(
              ElevatorConfig.TROUGH,
              Arm.PivotState.DOWN,
              Arm.RollerState.IDLE,
              Intake.PivotState.TROUGH,
              Intake.RollerState.TROUGH_OUT);
      case CORAL_PREPARE_SCORE ->
          StageTargets.of(
              coralElevator(coralLevel),
              Arm.PivotState.ABOVE_SCORE_CORAL,
              Arm.RollerState.IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case CORAL_START_SCORE ->
          StageTargets.of(
              coralElevator(coralLevel),
              startScorePivot(coralLevel),
              Arm.RollerState.SLOW_IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case CORAL_PLACE_SCORE ->
          StageTargets.of(
              placeScoreElevator(coralLevel),
              placeScorePivot(coralLevel),
              placeScoreRoller(coralLevel),
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case CORAL_AFTER_SCORE ->
          StageTargets.of(
              afterScoreElevator(coralLevel),
              afterScorePivot(coralLevel),
              afterScoreRoller(coralLevel),
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case SIDE_CHANGE ->
          StageTargets.of(
              ElevatorConfig.PRE_HANDOFF,
              Arm.PivotState.SAFE_INSIDE_ROBOT_ANGLE,
              Arm.RollerState.OFF,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_IDLE ->
          StageTargets.of(
              ElevatorConfig.ALGAE_REST,
              Arm.PivotState.ALGAE_UP,
              Arm.RollerState.ALGAE_IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_PRE_GET ->
          StageTargets.of(
              algaeElevator(algaeHeight),
              Arm.PivotState.SAFE_INSIDE_ROBOT_ANGLE,
              Arm.RollerState.IN,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_GET ->
          StageTargets.of(
              getAlgaeElevator(algaeHeight),
              Arm.PivotState.GET_ALGAE,
              Arm.RollerState.IN,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_POST_GET ->
          StageTargets.of(
              getAlgaeElevator(algaeHeight),
              Arm.PivotState.POST_ALGAE,
              Arm.RollerState.ALGAE_IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_REST ->
          StageTargets.of(
              ElevatorConfig.ALGAE_REST,
              Arm.PivotState.ALGAE_UP,
              Arm.RollerState.ALGAE_IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_PRE_GROUND ->
          StageTargets.of(
              ElevatorConfig.PRE_HANDOFF,
              Arm.PivotState.ALGAE_GROUND_PICKUP,
              Arm.RollerState.OFF,
              Intake.PivotState.DOWN,
              Intake.RollerState.OFF);
      case ALGAE_GROUND ->
          StageTargets.of(
              ElevatorConfig.GROUND_ALGAE_INTAKE,
              Arm.PivotState.ALGAE_GROUND_PICKUP,
              Arm.RollerState.IN,
              Intake.PivotState.DOWN,
              Intake.RollerState.OFF);
      case ALGAE_EXIT_GROUND ->
          StageTargets.of(
              ElevatorConfig.PRE_HANDOFF,
              Arm.PivotState.EXIT_ALGAE_GROUND_PICKUP,
              Arm.RollerState.ALGAE_IDLE,
              Intake.PivotState.DOWN,
              Intake.RollerState.OFF);
      case ALGAE_DESCORE ->
          StageTargets.of(
              getAlgaeElevator(algaeHeight),
              Arm.PivotState.DESCORE_ALGAE,
              Arm.RollerState.DESCORE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_PRE_BARGE ->
          StageTargets.of(
              ElevatorConfig.BARGE,
              Arm.PivotState.PRE_BARGE,
              Arm.RollerState.ALGAE_IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_SCORE_BARGE ->
          StageTargets.of(
              ElevatorConfig.BARGE,
              Arm.PivotState.BARGE_SCORE,
              Arm.RollerState.OUT,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_PRE_PROCESSOR ->
          StageTargets.of(
              ElevatorConfig.PROCESSOR,
              Arm.PivotState.PROCESSOR,
              Arm.RollerState.ALGAE_IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_SCORE_PROCESSOR ->
          StageTargets.of(
              ElevatorConfig.PROCESSOR,
              Arm.PivotState.PROCESSOR,
              Arm.RollerState.SLOW_OUT,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case CANCEL ->
          StageTargets.of(
              ElevatorConfig.PRE_HANDOFF,
              Arm.PivotState.SAFE_INSIDE_ROBOT_ANGLE,
              Arm.RollerState.OFF,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case FAULT_LATCHED ->
          StageTargets.of(
              ElevatorConfig.DOWN,
              Arm.PivotState.UP,
              Arm.RollerState.OFF,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
    };
  }

  private static double coralElevator(CoralLevel level) {
    return switch (level) {
      case L2 -> ElevatorConfig.L2;
      case L3 -> ElevatorConfig.L3;
      case L4 -> ElevatorConfig.L4;
      case L1 -> ElevatorConfig.TROUGH;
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
      case L2 -> ElevatorConfig.SCORE_L2;
      case L3 -> ElevatorConfig.SCORE_L3;
      case L4 -> ElevatorConfig.SCORE_L4;
      case L1 -> ElevatorConfig.TROUGH;
    };
  }

  private static Arm.PivotState placeScorePivot(CoralLevel level) {
    if (level == CoralLevel.L4) {
      return Arm.PivotState.L4_FINISH_SCORE_CORAL;
    }
    return Arm.PivotState.FINISH_SCORE_CORAL;
  }

  private static Arm.RollerState placeScoreRoller(CoralLevel level) {
    // L2 SlowOut 到点后启用；L3/L4 Off。此处声明 Place 阶段 roller，After 阶段才启用 L2 SlowOut。
    if (level == CoralLevel.L2) {
      return Arm.RollerState.SLOW_OUT;
    }
    return Arm.RollerState.OFF;
  }

  private static double afterScoreElevator(CoralLevel level) {
    return switch (level) {
      case L2 -> ElevatorConfig.POST_L2;
      case L3 -> ElevatorConfig.POST_L3;
      case L4 -> ElevatorConfig.PRE_HANDOFF;
      case L1 -> ElevatorConfig.TROUGH;
    };
  }

  private static Arm.PivotState afterScorePivot(CoralLevel level) {
    return switch (level) {
      case L2 -> Arm.PivotState.UP;
      case L3 -> Arm.PivotState.UP;
      case L4 -> Arm.PivotState.DOWN;
      case L1 -> Arm.PivotState.DOWN;
    };
  }

  private static Arm.RollerState afterScoreRoller(CoralLevel level) {
    // AfterL4=PreHandoff+Down+SlowOut；L3=PostL3+Up+SlowOut；L2=PostL2+Up+Out。
    return switch (level) {
      case L2 -> Arm.RollerState.OUT;
      case L3 -> Arm.RollerState.SLOW_OUT;
      case L4 -> Arm.RollerState.SLOW_OUT;
      case L1 -> Arm.RollerState.IDLE;
    };
  }

  private static double algaeElevator(AlgaePickupHeight height) {
    if (height == AlgaePickupHeight.LOW) {
      return ElevatorConfig.LOW_ALGAE;
    }
    return ElevatorConfig.HIGH_ALGAE;
  }

  private static double getAlgaeElevator(AlgaePickupHeight height) {
    // Get/Descore 用手选 preset 的另一个（取料时先 High 再降到 Low，或反之）。
    if (height == AlgaePickupHeight.LOW) {
      return ElevatorConfig.HIGH_ALGAE;
    }
    return ElevatorConfig.LOW_ALGAE;
  }

  private SuperstructureState() {}
}
