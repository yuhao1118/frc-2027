// 将底盘物理能力、标称反馈和任务预算转换为建轨与跟随的约束。
// 在线试调只改变跟随时的纠偏，不改变标称模型。
package frc.robot.pathplanning.input;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathConstraints;

public record TrajectoryConfig(
    RobotConfig config,
    PathConstraints limits,
    double steerRate,
    double headingAcceleration,
    Gains gains,
    double budgetSeconds) {
  public record Gains(double kpXy, double kpHeading) {}

  public static final double GOAL_TOLERANCE_METERS = .001;
  public static final double PASS_TOLERANCE_METERS = 0.10;
  public static final double SETTLE_POSITION_METERS = 0.03;
  public static final double SETTLE_ANGLE_RADIANS = Math.toRadians(1.5);
  public static final double SETTLE_SPEED_METERS_PER_SECOND = 0.10;
  public static final double SETTLE_OMEGA_RADIANS_PER_SECOND = 0.12;
  public static final double SETTLE_STABLE_SECONDS = 0.10;
  public static final double ADVANCE_WINDOW_SECONDS = 0.30;
  public static final double SWEEP_MAX_STEP_METERS = 0.5;
  public static final double GATE_CORRECTION_TIMEOUT_SECONDS = 2.0;

  public static TrajectoryConfig fromDriveLimits(
      RobotConfig config,
      double maxVelocity,
      double maxOmega,
      double maxSteerRate,
      double headingAcceleration,
      Gains gains,
      double budgetSeconds) {
    var limits = navigationLimits(config, maxVelocity, maxOmega);
    return new TrajectoryConfig(
        config, limits, maxSteerRate, headingAcceleration, gains, budgetSeconds);
  }

  /** 动态导航的单轴能力。组合运动、随速度下降的可用轮力和制动由库按各轮再约束。 */
  private static PathConstraints navigationLimits(
      RobotConfig config, double maxVelocity, double maxOmega) {
    var module = config.moduleConfig;
    double torque = module.driveMotor.getTorque(module.driveCurrentLimit) - module.torqueLoss;
    double force = Math.min(config.maxTorqueFriction, torque) / module.wheelRadiusMeters;
    double speed = Math.min(maxVelocity, module.maxDriveVelocityMPS);
    double omega = maxOmega;
    double moment = 0;

    for (double radius : config.modulePivotDistance) {
      omega = Math.min(omega, module.maxDriveVelocityMPS / radius);
      moment += force * radius;
    }

    if (!(force > 0 && speed > 0 && omega > 0 && moment > 0)) {
      throw new IllegalArgumentException("drive limits");
    }

    return new PathConstraints(
        speed, force * config.numModules / config.massKG, omega, moment / config.MOI);
  }

  // 只给单目标参考轨迹留出反馈纠偏余量。搜索、跟随及多点区间仍以 navigationLimits 为界。
  public PathConstraints goalTrackingLimits() {
    double accel = Math.min(limits.maxAccelerationMPSSq(), trackingAcceleration());
    var module = config.moduleConfig;
    var motor = module.driveMotor;
    double noLoad =
        motor.getVelocity(module.torqueLoss, motor.nominalVoltage) * module.wheelRadiusMeters;
    double speed = noLoad - gains.kpXy() * PASS_TOLERANCE_METERS;

    return new PathConstraints(
        Math.min(limits.maxVelocityMPS(), speed),
        accel,
        limits.maxAngularVelocityRadPerSec(),
        limits.maxAngularAccelerationRadPerSecSq());
  }

  // 一个反馈响应时间内，由加速度引起的位移不超过过门容差。
  public double trackingAcceleration() {
    double response = 1 / gains.kpXy();
    return 2 * PASS_TOLERANCE_METERS / (response * response);
  }
}
