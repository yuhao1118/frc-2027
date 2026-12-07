// 纯函数：每周期按实测 clamp effective（forward/inverse 按实测 intake 选，intake 收起许可始终查 Up inverse）。
// 输入 immutable stageTarget + measuredSnapshot，输出 effective goals。不读子系统、不读场地。
package frc.robot.subsystems.superstructure;

import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.intake.Intake.PivotState;
import org.wpilib.math.util.MathUtil;

/**
 * 每周期运动约束：constrainMotion 按实测 clamp effective。
 *
 * <p>选表：intake 实测 Down+稳定时 forward/inverse 都用 7 点表；否则用 20 点表。 intake 收起许可 始终查 Up inverse 20 点表（不看
 * intake 实测姿态选表）。
 */
public final class MotionConstrainer {
  private static final double ELEVATOR_MARGIN_METERS = 0.0127;
  private static final double MAX_EXTENSION = ElevatorConfig.BARGE;
  private static final double PI_EPS = 1e-4;
  private static final double INTAKE_DOWN_TOLERANCE_RAD = Math.toRadians(7.0);
  private static final double INTAKE_STABLE_VELOCITY_RAD_S = 0.1;

  /** 实测快照：电梯高度、arm 角/速度、intake 角/速度。 */
  public record MeasuredSnapshot(
      double elevatorMeters,
      double armRad,
      double armVelocityRadS,
      double intakeRad,
      double intakeVelocityRadS) {}

  /** 每周期 effective 目标。 */
  public record EffectiveGoals(double elevatorMeters, double armRad, double intakeRad) {}

  /**
   * 每周期按实测 clamp effective。
   *
   * @param stageTarget 锁定的阶段目标（resolveStageTarget 输出）
   * @param measured 实测快照
   * @param requestedIntakeRad 请求的 intake 目标（用于收起许可判断）
   */
  public static EffectiveGoals constrainMotion(
      StageTargetResolver.StageTarget stageTarget,
      MeasuredSnapshot measured,
      double requestedIntakeRad) {
    boolean intakeDownAndStable = isIntakeDownAndStable(measured);
    var fwdTable =
        intakeDownAndStable ? ArmElevatorTables.forwardIntakeDown() : ArmElevatorTables.forwardUp();
    var invTable =
        intakeDownAndStable ? ArmElevatorTables.inverseIntakeDown() : ArmElevatorTables.inverseUp();

    // 电梯 effective：armFreedomFromMeasuredArm → elevatorMin。
    double armFreedomFromMeasuredArm = StageTargetResolver.armFreedomFromAngle(measured.armRad());
    double elevatorMin = fwdTable.get(armFreedomFromMeasuredArm) + ELEVATOR_MARGIN_METERS;
    double effElevator =
        Math.clamp(Math.max(stageTarget.elevatorMeters(), elevatorMin), 0.0, MAX_EXTENSION);

    // 手臂 effective：armFreedomFromElev → center±limit。
    double armFreedomFromElev = invTable.get(measured.elevatorMeters());
    double effArm = constrainArmAngle(stageTarget.armRad(), measured.armRad(), armFreedomFromElev);

    // intake 收起许可：始终查 Up inverse 20 点表。
    double effIntake = constrainIntakeUp(stageTarget.intakeRad(), requestedIntakeRad, measured);
    return new EffectiveGoals(effElevator, effArm, effIntake);
  }

  // 手臂 effective：满自由直接放行，部分自由 center±limit∩物理行程。
  static double constrainArmAngle(double stageArmRad, double measuredArmRad, double limit) {
    if (Math.abs(limit - Math.PI) < PI_EPS) {
      // 满自由：直接放行 stageTarget，仅受 ±350° 物理限制。
      return Math.clamp(stageArmRad, Math.toRadians(-350.0), Math.toRadians(350.0));
    }
    double center = measuredArmRad >= 0 ? Math.PI : -Math.PI;
    double lo = Math.max(center - limit, Math.toRadians(-350.0));
    double hi = Math.min(center + limit, Math.toRadians(350.0));
    return Math.clamp(stageArmRad, lo, hi);
  }

  // intake 收起许可：reqIntake=Up 且 arm 实测在 Up 不安全区时，留在 Down 不收起。始终查 Up inverse。
  static double constrainIntakeUp(
      double stageIntakeRad, double requestedIntakeRad, MeasuredSnapshot measured) {
    if (requestedIntakeRad > PivotState.UP.angleRad() + 1e-9) {
      // 请求的不是 Up（如 Down/Trough），直接放行 stageTarget。
      return stageIntakeRad;
    }
    double upFreedom = ArmElevatorTables.inverseUp().get(measured.elevatorMeters());
    double armAbs = Math.abs(MathUtil.angleModulus(measured.armRad()));
    // arm 在 Up 不安全区（|armModulus| < π - upFreedom）时留在 Down。
    if (armAbs < Math.PI - upFreedom - PI_EPS) {
      return PivotState.DOWN.angleRad();
    }
    return stageIntakeRad;
  }

  static boolean isIntakeDownAndStable(MeasuredSnapshot measured) {
    return Math.abs(measured.intakeRad() - PivotState.DOWN.angleRad()) < INTAKE_DOWN_TOLERANCE_RAD
        && Math.abs(measured.intakeVelocityRadS()) < INTAKE_STABLE_VELOCITY_RAD_S;
  }

  private MotionConstrainer() {}
}
