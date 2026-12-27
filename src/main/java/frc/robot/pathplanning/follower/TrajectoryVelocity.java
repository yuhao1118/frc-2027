// 从本拍的场地参考和估计位姿计算速度。只有纠偏使用启动时读到的增益。
// 制动和斜坡使用本门的区间限制及上拍实际给出的速度，不持有跟随进度。
package frc.robot.pathplanning.follower;

import static frc.robot.pathplanning.input.TrajectoryConfig.PASS_TOLERANCE_METERS;

import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import frc.robot.pathplanning.planner.TrajectorySegment.Gate;
import frc.robot.pathplanning.planner.TrajectorySegment.Kind;
import frc.robot.pathplanning.planner.TrajectorySegment.Sample;
import java.util.OptionalDouble;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

record TrajectoryVelocity(Gains feedback) {
  ChassisVelocities calculate(
      Sample target,
      Pose2d pose,
      Gate gate,
      boolean clamped,
      OptionalDouble exit,
      ChassisVelocities lastCommand,
      double dt) {
    var raw = fieldVelocity(target, pose);

    if (!isFinite(raw)) {
      return raw;
    }

    // 下一段更慢时，车要在进入门区时就降到出口限速。制动距离只算到容差区边缘。
    var limit = gate.approach();
    double speedLimit = limit.maxVelocityMPS();
    double acceleration = limit.maxAccelerationMPSSq();

    if (exit.isPresent()) {
      double distance = pose.getTranslation().getDistance(gate.pose().getTranslation());
      double remaining = Math.max(0, distance - PASS_TOLERANCE_METERS);
      double speed = exit.getAsDouble();
      speedLimit = Math.min(speedLimit, Math.sqrt(speed * speed + 2 * acceleration * remaining));
    }

    if (clamped && gate.kind() == Kind.SETTLE) {
      double remaining = pose.getTranslation().getDistance(target.pose().getTranslation());
      speedLimit = Math.min(speedLimit, Math.sqrt(2 * acceleration * remaining));
    }

    return limitVelocity(
        raw,
        speedLimit,
        acceleration,
        limit.maxAngularVelocityRadPerSec(),
        limit.maxAngularAccelerationRadPerSecSq(),
        lastCommand,
        dt);
  }

  private ChassisVelocities fieldVelocity(Sample target, Pose2d pose) {
    double x = target.pose().getX() - pose.getX();
    double y = target.pose().getY() - pose.getY();
    double heading = target.pose().getRotation().minus(pose.getRotation()).getRadians();

    return new ChassisVelocities(
        target.vx() + feedback.kpXy() * x,
        target.vy() + feedback.kpXy() * y,
        target.omega() + feedback.kpHeading() * heading);
  }

  static boolean isFinite(ChassisVelocities v) {
    return Double.isFinite(v.vx) && Double.isFinite(v.vy) && Double.isFinite(v.omega);
  }

  private static ChassisVelocities limitVelocity(
      ChassisVelocities raw,
      double maxSpeed,
      double maxAccel,
      double maxOmega,
      double angularAcceleration,
      ChassisVelocities lastCommand,
      double dt) {
    double targetVx = raw.vx;
    double targetVy = raw.vy;
    double targetSpeed = Math.hypot(targetVx, targetVy);

    if (targetSpeed > maxSpeed) {
      double scale = maxSpeed / targetSpeed;
      targetVx *= scale;
      targetVy *= scale;
    }

    // 平移按合速度限制加速度，避免两轴分别限幅改变方向。
    double vx = targetVx;
    double vy = targetVy;
    double deltaSpeed = Math.hypot(targetVx - lastCommand.vx, targetVy - lastCommand.vy);

    if (deltaSpeed > 0) {
      double maxDelta = maxAccel * dt;
      double ramp = 1;

      if (maxDelta < deltaSpeed) {
        ramp = maxDelta / deltaSpeed;
      }

      vx = lastCommand.vx + (targetVx - lastCommand.vx) * ramp;
      vy = lastCommand.vy + (targetVy - lastCommand.vy) * ramp;
    }

    double maxOmegaStep = angularAcceleration * dt;
    double omega =
        Math.clamp(raw.omega, lastCommand.omega - maxOmegaStep, lastCommand.omega + maxOmegaStep);

    omega = Math.clamp(omega, -maxOmega, maxOmega);
    return new ChassisVelocities(vx, vy, omega);
  }
}
