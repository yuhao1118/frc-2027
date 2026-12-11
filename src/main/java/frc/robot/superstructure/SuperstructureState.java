// 状态表：上层流程的全部状态，以及每个状态让三个机构做什么、手臂滚筒何时转动。
// 这里只有目标；状态的转移和完成条件写在流程文件 CoralGraph 和 AlgaeGraph 里。
package frc.robot.superstructure;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.intake.Intake;
import frc.robot.superstructure.GameContext.AlgaePickupHeight;
import frc.robot.superstructure.GameContext.CoralLevel;

/** 状态表：每个状态让三个机构做什么，以及手臂滚筒何时转动。 */
public final class SuperstructureState {
  /** 上层流程的状态：一个枚举值是业务上的一步。 */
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

  /** 一个状态的机构目标：电梯高度、手臂的姿态和滚筒、intake 的姿态和滚筒。 */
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

  /** 出料时机：手臂滚筒什么时候真的转动。持有指确认 Coral 在手臂上。 */
  public enum FeedTiming {
    /** 始终按状态表里的滚筒状态。 */
    ALWAYS,
    /** 确认持有 Coral 之后才转动，不等到位。 */
    WHEN_HOLDING_CORAL,
    /** 到位之后才转动。 */
    WHEN_READY,
    /** 到位并且确认持有 Coral 之后才转动。 */
    WHEN_READY_AND_HOLDING_CORAL
  }

  /** 每个状态让三个机构做什么。固定的直接写数值，随选择变化的调用方法。 */
  public static StageTargets targets(SystemState state, GameContext game) {
    CoralLevel coralLevel = game.coralLevel();
    AlgaePickupHeight algaeHeight = game.algaePickupHeight();
    return switch (state) {
      case CORAL_IDLE ->
          StageTargets.of(
              SuperstructureConstants.PRE_HANDOFF,
              Arm.PivotState.DOWN,
              Arm.RollerState.IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case CORAL_GROUND_INTAKE ->
          StageTargets.of(
              SuperstructureConstants.PRE_HANDOFF,
              Arm.PivotState.DOWN,
              Arm.RollerState.IDLE,
              Intake.PivotState.DOWN,
              Intake.RollerState.IN);
      case CORAL_PRE_HANDOFF, CORAL_PRE_TRANSFER ->
          StageTargets.of(
              SuperstructureConstants.HANDOFF,
              Arm.PivotState.DOWN,
              Arm.RollerState.IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case CORAL_HANDOFF ->
          StageTargets.of(
              SuperstructureConstants.HANDOFF,
              Arm.PivotState.DOWN,
              Arm.RollerState.IN,
              Intake.PivotState.UP,
              Intake.RollerState.OUT);
      case CORAL_ARM_SOURCE ->
          StageTargets.of(
              SuperstructureConstants.DOWN,
              Arm.PivotState.UP,
              Arm.RollerState.IN,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case CORAL_SOURCE_INTAKE ->
          StageTargets.of(
              SuperstructureConstants.SOURCE_INTAKE,
              Arm.PivotState.DOWN,
              Arm.RollerState.IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.IN);
      case CORAL_REVERSE_HANDOFF ->
          StageTargets.of(
              SuperstructureConstants.PRE_HANDOFF,
              Arm.PivotState.DOWN,
              Arm.RollerState.OUT,
              Intake.PivotState.UP,
              Intake.RollerState.IN);
      case CORAL_PRE_TROUGH ->
          StageTargets.of(
              SuperstructureConstants.TROUGH,
              Arm.PivotState.DOWN,
              Arm.RollerState.IDLE,
              Intake.PivotState.TROUGH,
              Intake.RollerState.OFF);
      case CORAL_TROUGH ->
          StageTargets.of(
              SuperstructureConstants.TROUGH,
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
      // 切换手臂侧的电梯高度固定；手臂姿态随子阶段变化，实际目标由 CoralGraph 给出。
      case SIDE_CHANGE ->
          StageTargets.of(
              SuperstructureConstants.PRE_HANDOFF,
              Arm.PivotState.SAFE_INSIDE_ROBOT_ANGLE,
              Arm.RollerState.OFF,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_IDLE, ALGAE_REST ->
          StageTargets.of(
              SuperstructureConstants.ALGAE_REST,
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
      case ALGAE_PRE_GROUND ->
          StageTargets.of(
              SuperstructureConstants.PRE_HANDOFF,
              Arm.PivotState.ALGAE_GROUND_PICKUP,
              Arm.RollerState.OFF,
              Intake.PivotState.DOWN,
              Intake.RollerState.OFF);
      case ALGAE_GROUND ->
          StageTargets.of(
              SuperstructureConstants.GROUND_ALGAE_INTAKE,
              Arm.PivotState.ALGAE_GROUND_PICKUP,
              Arm.RollerState.IN,
              Intake.PivotState.DOWN,
              Intake.RollerState.OFF);
      case ALGAE_EXIT_GROUND ->
          StageTargets.of(
              SuperstructureConstants.PRE_HANDOFF,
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
              SuperstructureConstants.BARGE,
              Arm.PivotState.PRE_BARGE,
              Arm.RollerState.ALGAE_IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_SCORE_BARGE ->
          StageTargets.of(
              SuperstructureConstants.BARGE,
              Arm.PivotState.BARGE_SCORE,
              Arm.RollerState.OUT,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_PRE_PROCESSOR ->
          StageTargets.of(
              SuperstructureConstants.PROCESSOR,
              Arm.PivotState.PROCESSOR,
              Arm.RollerState.ALGAE_IDLE,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case ALGAE_SCORE_PROCESSOR ->
          StageTargets.of(
              SuperstructureConstants.PROCESSOR,
              Arm.PivotState.PROCESSOR,
              Arm.RollerState.SLOW_OUT,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case CANCEL ->
          StageTargets.of(
              SuperstructureConstants.PRE_HANDOFF,
              Arm.PivotState.SAFE_INSIDE_ROBOT_ANGLE,
              Arm.RollerState.OFF,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
      case FAULT_LATCHED ->
          StageTargets.of(
              SuperstructureConstants.DOWN,
              Arm.PivotState.UP,
              Arm.RollerState.OFF,
              Intake.PivotState.UP,
              Intake.RollerState.OFF);
    };
  }

  /** 手臂滚筒何时转动。没有列出的状态始终按状态表里的滚筒状态。 */
  public static FeedTiming feedTiming(SystemState state) {
    return switch (state) {
      case CORAL_PLACE_SCORE -> FeedTiming.WHEN_READY_AND_HOLDING_CORAL;
      case CORAL_AFTER_SCORE -> FeedTiming.WHEN_HOLDING_CORAL;
      case ALGAE_SCORE_BARGE, ALGAE_SCORE_PROCESSOR -> FeedTiming.WHEN_READY;
      default -> FeedTiming.ALWAYS;
    };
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

  private static Arm.RollerState placeScoreRoller(CoralLevel level) {
    // SuperstructureConstants.L2–SuperstructureConstants.L4 下压到位后慢速出料；L1 走槽位。
    if (level == CoralLevel.L1) {
      return Arm.RollerState.OFF;
    }
    return Arm.RollerState.SLOW_OUT;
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

  private SuperstructureState() {}
}
