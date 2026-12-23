// 机构运动学：手臂、电梯和 intake 会互相干涉，这里按它们的实测位置算出互不碰撞的目标。
// 进入一个状态时算出这一步的数值目标，每个周期按实测位置限制目标。纯函数，不含赛题规则。
package frc.robot.superstructure;

import frc.robot.field.ReefGeometry.ReefContext;
import frc.robot.field.ReefGeometry.ReefSide;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.Arm.Side;
import frc.robot.subsystems.arm.ArmConfig;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.intake.Intake.PivotState;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.math.util.MathUtil;

/** 手臂、电梯和 intake 之间的运动学关系：手臂自由度与电梯最低高度的对应表，以及由此得出的目标限制。 */
public final class MechanismKinematics {
  // 电梯目标在对应最低高度之上再留的余量（0.5 in）。
  private static final double ELEVATOR_MARGIN_METERS = 0.0127;
  private static final double PI_EPS = 1e-4;
  private static final double INTAKE_STOW_CLEARANCE_RAD = Math.toRadians(7.0);

  /** 这一步的数值目标：锁定后的电梯高度、手臂角度和 intake 角度。 */
  public record StageTarget(double elevatorMeters, double armRad, double intakeRad) {}

  /** 同一周期读到的三个位置和 intake 是否已放下并停稳。 */
  public record MeasuredSnapshot(
      double elevatorMeters, double armRad, double intakeRad, boolean intakeDownAndStable) {}

  /** 每个周期的有效目标：按实测位置限制之后，实际下发给三个机构的目标。 */
  public record EffectiveGoals(double elevatorMeters, double armRad, double intakeRad) {}

  // armFreedom（弧度）→ elevatorHeight（米），源 1778 Constants.kt L154-176 的测量点，intake 收起时用。
  // armFreedom 是手臂还能转多少：竖直向上为 0，水平为 90°，竖直向下为 180°。
  private static final double[][] ARM_ELEVATOR_PAIRS = {
    {Math.toRadians(7.0), 0.0}, // arm up elevator down
    {Math.toRadians(18.775917), 0.044542},
    {Math.toRadians(26.241907), 0.068086},
    {Math.toRadians(34.899764), 0.100567},
    {Math.toRadians(44.171701), 0.137335},
    {Math.toRadians(55.042173), 0.184139},
    {Math.toRadians(68.556032), 0.253736},
    {Math.toRadians(180.0 - 96.880), 0.324134},
    {Math.toRadians(180.0 - 87.206214), 0.371332},
    {Math.toRadians(180.0 - 82.416832), 0.396130},
    {Math.toRadians(180.0 - 71.851303), 0.441318},
    {Math.toRadians(180.0 - 68.941494), 0.483176},
    {Math.toRadians(180.0 - 65.996990), 0.521174},
    {Math.toRadians(180.0 - 64.161654), 0.558276},
    {Math.toRadians(180.0 - 62.064537), 0.619367},
    {Math.toRadians(180.0 - 58.290246), 0.654566},
    {Math.toRadians(180.0 - 55.419787), 0.701323 - .0254},
    {Math.toRadians(180.0 - 47.462013), 0.750120 - .0254},
    {Math.toRadians(180.0 - 40.585547), 0.802161 - .0254},
    {Math.toRadians(180.0), 0.827198} // arm down elevator up
  };

  // intake 实际放下时用，源 1778 Constants.kt L178-189。
  private static final double[][] ARM_ELEVATOR_INTAKE_DOWN_PAIRS = {
    {Math.toRadians(88.0), 0.0}, // elevator up so intake can move
    {Math.toRadians(103.296), 0.12},
    {Math.toRadians(113.75), 0.202},
    {Math.toRadians(117.77), 0.333},
    {Math.toRadians(131.77), 0.456},
    {Math.toRadians(137.593), 0.533},
    {Math.toRadians(180.0), 0.660} // elevator safe height
  };

  // 两组表各有正向（armFreedom → 电梯最低高度）和反向（电梯高度 → armFreedom）两份。
  private static final InterpolatingDoubleTreeMap FORWARD_UP = buildForward(ARM_ELEVATOR_PAIRS);
  private static final InterpolatingDoubleTreeMap INVERSE_UP = buildInverse(ARM_ELEVATOR_PAIRS);
  private static final InterpolatingDoubleTreeMap FORWARD_INTAKE_DOWN =
      buildForward(ARM_ELEVATOR_INTAKE_DOWN_PAIRS);
  private static final InterpolatingDoubleTreeMap INVERSE_INTAKE_DOWN =
      buildInverse(ARM_ELEVATOR_INTAKE_DOWN_PAIRS);

  /**
   * 进入一个状态时调用一次，算出这一步的数值目标。
   *
   * <p>电梯高度取请求值和“手臂转到目标角度所需的最低高度”中较大的一个。forward 表按最终的 intake 姿态选。手臂角度在请求姿态的正负两支里选一支：给出 reef 侧时按
   * reef 选转动方向，否则选离实测最近的合法角。
   *
   * @param armMeasuredRad 当前手臂实测角，用来选连续的一支
   * @param reefSide 这一步锁定的 reef 侧；不涉及 reef 时为 NEITHER
   */
  public static StageTarget resolveStageTarget(
      double requestedElevator,
      Arm.PivotState armPivot,
      Side side,
      double armMeasuredRad,
      PivotState finalIntakePivot,
      ReefSide reefSide) {
    double armTargetRad = selectArmAngle(armPivot.angleFor(side), armMeasuredRad, reefSide);
    double targetFreedom = armFreedomFromAngle(armTargetRad);
    double elevatorMin =
        selectForwardTable(finalIntakePivot).get(targetFreedom) + ELEVATOR_MARGIN_METERS;
    double finalElevator =
        Math.clamp(Math.max(requestedElevator, elevatorMin), 0.0, ElevatorConfig.MAX_HEIGHT_METERS);
    return new StageTarget(finalElevator, armTargetRad, finalIntakePivot.angleRad());
  }

  // PivotState 的原角在 [-π, π]，±350° 行程内至多还有一个反向绕行的等价角。
  static double selectArmAngle(double raw, double measured, ReefSide reefSide) {
    double other = raw - Math.copySign(2.0 * Math.PI, raw);
    if (other < ArmConfig.MIN_RAD || other > ArmConfig.MAX_RAD) {
      return raw;
    }
    if (reefSide == ReefSide.NEITHER) {
      if (Math.abs(other - measured) < Math.abs(raw - measured)) {
        return other;
      }
      return raw;
    }
    // 有 reef 时优先走远离它的一侧。已越过水平位置则留在原分支。
    boolean usePositive =
        (reefSide == ReefSide.RIGHT && measured >= Math.PI / 2)
            || (reefSide == ReefSide.LEFT && measured > -Math.PI / 2);
    if (usePositive) {
      return Math.max(raw, other);
    }
    return Math.min(raw, other);
  }

  /**
   * 离 reef 太近时限制手臂的目标，不让它转向 reef。
   *
   * <p>reefClampActive 为 false 时不限制。限制生效但定位不可信时，手臂保持当前角度。定位可信且已离开 reef 的安全距离时，不限制。
   */
  static double clampReefProximity(
      double armTarget, double armMeasuredRad, ReefContext reef, boolean reefClampActive) {
    if (!reefClampActive) {
      return armTarget;
    }
    if (!reef.localizationValid() || !reef.allianceKnown()) {
      // 不可信时保持当前 arm 角，等待定位恢复。
      return armMeasuredRad;
    }
    if (reef.atSafeReefDistance()) {
      return armTarget;
    }
    // 手臂在上半圈且 reef 在右：目标不能越过车内的安全角度。
    boolean crossingFromAbove =
        armMeasuredRad > Math.PI / 2
            && armTarget < Math.PI / 2
            && reef.sideCloserToReef() == ReefSide.RIGHT;
    if (crossingFromAbove) {
      return Math.max(armTarget, Arm.PivotState.SAFE_INSIDE_ROBOT_ANGLE.angleFor(Side.RIGHT));
    }
    // 手臂在下半圈且 reef 在左：目标不能越过车内的安全角度。
    boolean crossingFromBelow =
        armMeasuredRad < -Math.PI / 2
            && armTarget > -Math.PI / 2
            && reef.sideCloserToReef() == ReefSide.LEFT;
    if (crossingFromBelow) {
      return Math.min(armTarget, Arm.PivotState.SAFE_INSIDE_ROBOT_ANGLE.angleFor(Side.LEFT));
    }
    return armTarget;
  }

  /** 每周期按实测位置和 intake 状态计算允许的最低高度、转角和收起位置。 */
  public static EffectiveGoals constrainMotion(StageTarget stageTarget, MeasuredSnapshot measured) {
    double elevatorMin;
    double armFreedomFromElevator;
    if (measured.intakeDownAndStable()) {
      elevatorMin =
          FORWARD_INTAKE_DOWN.get(armFreedomFromAngle(measured.armRad())) + ELEVATOR_MARGIN_METERS;
      armFreedomFromElevator = INVERSE_INTAKE_DOWN.get(measured.elevatorMeters());
    } else {
      elevatorMin = FORWARD_UP.get(armFreedomFromAngle(measured.armRad())) + ELEVATOR_MARGIN_METERS;
      armFreedomFromElevator = INVERSE_UP.get(measured.elevatorMeters());
    }
    // 收辊中途外辊会穿过最远臂轮下方。先留在预交接高度，再下到原交接目标。
    if (stageTarget.intakeRad() == PivotState.UP.angleRad()
        && measured.intakeRad() > INTAKE_STOW_CLEARANCE_RAD
        && Math.abs(MathUtil.angleModulus(stageTarget.armRad())) < Math.toRadians(20)) {
      elevatorMin = Math.max(elevatorMin, SuperstructureConstants.PRE_HANDOFF);
    }
    double effectiveElevator =
        Math.clamp(
            Math.max(stageTarget.elevatorMeters(), elevatorMin),
            0.0,
            ElevatorConfig.MAX_HEIGHT_METERS);
    double effectiveArm =
        constrainArmAngle(stageTarget.armRad(), measured.armRad(), armFreedomFromElevator);
    double effectiveIntake = constrainIntakeUp(stageTarget.intakeRad(), measured);
    return new EffectiveGoals(effectiveElevator, effectiveArm, effectiveIntake);
  }

  /** 手臂有效目标：电梯高度允许的转角是满自由时直接放行，否则限制在以当前朝向为中心的允许范围内。 */
  static double constrainArmAngle(double stageArmRad, double measuredArmRad, double limit) {
    if (Math.abs(limit - Math.PI) < PI_EPS) {
      return Math.clamp(stageArmRad, ArmConfig.MIN_RAD, ArmConfig.MAX_RAD);
    }
    // 中心取离实测较近的竖直方向：实测在正半圈时中心为 +π，反之为 -π。
    double center = Math.copySign(Math.PI, measuredArmRad);
    double lowerBound = Math.max(center - limit, ArmConfig.MIN_RAD);
    double upperBound = Math.min(center + limit, ArmConfig.MAX_RAD);
    return Math.clamp(stageArmRad, lowerBound, upperBound);
  }

  // intake 收起许可：请求收起、而实测手臂还在收起不安全的区域时，留在放下的位置。始终按 intake 收起的表判断。
  private static double constrainIntakeUp(double stageIntakeRad, MeasuredSnapshot measured) {
    boolean stowing = stageIntakeRad <= PivotState.UP.angleRad() + 1e-9;
    if (!stowing) {
      return stageIntakeRad;
    }
    double upFreedom = INVERSE_UP.get(measured.elevatorMeters());
    double armDistanceFromVertical = Math.abs(MathUtil.angleModulus(measured.armRad()));
    // 手臂离竖直方向不够远时，收起不安全。
    boolean unsafeToStow = armDistanceFromVertical < Math.PI - upFreedom - PI_EPS;
    if (unsafeToStow) {
      return PivotState.DOWN.angleRad();
    }
    return stageIntakeRad;
  }

  /** 手臂自由度：竖直向上为 0，水平为 π/2，竖直向下为 π。 */
  static double armFreedomFromAngle(double armRad) {
    return Math.PI - Math.abs(MathUtil.angleModulus(armRad));
  }

  // forward 表按最终的 intake 姿态选：放下用 7 点表，其余用 20 点表。
  private static InterpolatingDoubleTreeMap selectForwardTable(PivotState finalIntakePivot) {
    if (finalIntakePivot == PivotState.DOWN) {
      return FORWARD_INTAKE_DOWN;
    }
    return FORWARD_UP;
  }

  /** 20 点表（intake 收起时用）：armFreedom → 电梯最低高度。 */
  static InterpolatingDoubleTreeMap forwardUp() {
    return FORWARD_UP;
  }

  /** 20 点表：电梯高度 → armFreedom。 */
  static InterpolatingDoubleTreeMap inverseUp() {
    return INVERSE_UP;
  }

  /** 7 点表（intake 放下时用）：armFreedom → 电梯最低高度。 */
  static InterpolatingDoubleTreeMap forwardIntakeDown() {
    return FORWARD_INTAKE_DOWN;
  }

  /** 7 点表：电梯高度 → armFreedom。 */
  static InterpolatingDoubleTreeMap inverseIntakeDown() {
    return INVERSE_INTAKE_DOWN;
  }

  private static InterpolatingDoubleTreeMap buildForward(double[][] pairs) {
    var map = new InterpolatingDoubleTreeMap();
    for (double[] pair : pairs) {
      map.put(pair[0], pair[1]);
    }
    return map;
  }

  // 反向表把 key 和 value 互换。正向表的 key 单调递增，value 也单调递增。
  private static InterpolatingDoubleTreeMap buildInverse(double[][] pairs) {
    var map = new InterpolatingDoubleTreeMap();
    for (double[] pair : pairs) {
      map.put(pair[1], pair[0]);
    }
    return map;
  }

  private MechanismKinematics() {}
}
