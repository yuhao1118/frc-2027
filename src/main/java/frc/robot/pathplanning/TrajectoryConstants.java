// 标定自动的速度限制、过点门容差与跟随器调参。
// 数值采用 SI 单位，不保存共享控制器或命令状态。
package frc.robot.pathplanning;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathConstraints;
import frc.robot.pathplanning.GatedTrajectoryFollower.GateConfig;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tolerance;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tuning;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig.DriveModel;
import java.util.List;

/** SI 单位标定路线限制与过点跟随调参；不保存共享控制器或可变命令实例。 */
public final class TrajectoryConstants {
  private TrajectoryConstants() {}

  public static final double MAX_VELOCITY_METERS_PER_SECOND = 3;
  public static final double MAX_ACCELERATION_METERS_PER_SECOND_SQUARED = 3;
  public static final double SETTLE_TIMEOUT_SECONDS = 1;

  /** 动态寻路超过此跟偏距离就停车，短程建轨时预留同样的余量。 */
  public static final double MAX_TRACKING_ERROR_METERS = 0.25;

  /** 动态导航的单轴能力。组合运动、随速度下降的可用轮力和制动由库按各轮再约束。 */
  public static PathConstraints navigationLimits(DriveModel drive, RobotConfig config) {
    var module = config.moduleConfig;
    double torque = module.driveMotor.getTorque(module.driveCurrentLimit) - module.torqueLoss;
    double force = Math.min(config.maxTorqueFriction, torque) / module.wheelRadiusMeters;
    double speed = Math.min(drive.maxVelocity(), module.maxDriveVelocityMPS);
    double omega = drive.maxOmega();
    double moment = 0;
    for (double radius : config.modulePivotDistance) {
      omega = Math.min(omega, module.maxDriveVelocityMPS / radius);
      moment += force * radius;
    }
    if (!(force > 0 && speed > 0 && omega > 0 && moment > 0))
      throw new IllegalArgumentException("drive limits");
    return new PathConstraints(
        speed, force * config.numModules / config.massKG, omega, moment / config.MOI);
  }

  // 过点门控参数。
  public static final double PASS_TOLERANCE_METERS = 0.10;
  public static final double SETTLE_POSITION_METERS = 0.03;
  public static final double SETTLE_ANGLE_RADIANS = Math.toRadians(1.5);
  public static final double SETTLE_SPEED_METERS_PER_SECOND = 0.10;
  public static final double SETTLE_OMEGA_RADIANS_PER_SECOND = 0.12;
  public static final double SETTLE_STABLE_SECONDS = 0.10;
  public static final double ADVANCE_WINDOW_SECONDS = 0.30;
  public static final double SWEEP_MAX_STEP_METERS = 0.5;
  public static final double GATE_CORRECTION_TIMEOUT_SECONDS = 2.0;

  /** 标定路线门容差：无逐点覆盖，pass/settle 均用默认；末端自动补 settle。 */
  public static GateConfig gateConfig() {
    return new GateConfig(
        List.of(),
        List.of(),
        Tolerance.pass(PASS_TOLERANCE_METERS),
        Tolerance.settle(
            SETTLE_POSITION_METERS,
            SETTLE_ANGLE_RADIANS,
            SETTLE_SPEED_METERS_PER_SECOND,
            SETTLE_OMEGA_RADIANS_PER_SECOND,
            SETTLE_STABLE_SECONDS));
  }

  public static Tuning pathfindTuning(PathConstraints limits) {
    return new Tuning(
        Drive.TRANSLATION_KP,
        Drive.HEADING_KP,
        limits.maxVelocityMPS(),
        limits.maxAccelerationMPSSq(),
        limits.maxAngularAccelerationRadPerSecSq(),
        ADVANCE_WINDOW_SECONDS,
        GATE_CORRECTION_TIMEOUT_SECONDS,
        SWEEP_MAX_STEP_METERS);
  }

  /** 跟随器调参：增益沿用 Drive 示例值，限速用标定路线限制。 */
  public static Tuning followerTuning() {
    return new Tuning(
        Drive.TRANSLATION_KP,
        Drive.HEADING_KP,
        MAX_VELOCITY_METERS_PER_SECOND,
        MAX_ACCELERATION_METERS_PER_SECOND_SQUARED,
        Drive.HEADING_ACCELERATION,
        ADVANCE_WINDOW_SECONDS,
        GATE_CORRECTION_TIMEOUT_SECONDS,
        SWEEP_MAX_STEP_METERS);
  }
}
