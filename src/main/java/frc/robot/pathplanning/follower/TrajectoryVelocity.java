// 把本拍参考的场地速度与位姿纠偏相加，再按本门约束限速。
// 平移按整个向量限制加速度，避免分别限制两轴时改变方向。
package frc.robot.pathplanning.follower;

import static frc.robot.pathplanning.input.TrajectoryConfig.PASS_TOLERANCE_METERS;

import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import frc.robot.pathplanning.planner.TrajectorySegment.Gate;
import frc.robot.pathplanning.planner.TrajectorySegment.Kind;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

record TrajectoryVelocity(double kpXy, double kpHeading) {
  ChassisVelocities calculate(
      PathPlannerTrajectoryState target,
      Pose2d pose,
      Gate gate,
      boolean clamped,
      double exitSpeed,
      ChassisVelocities previous,
      double dt) {
    var error = target.pose.getTranslation().minus(pose.getTranslation());
    double angle = target.pose.getRotation().minus(pose.getRotation()).getRadians();
    var feedforward = target.fieldSpeeds;
    var velocity = new Translation2d(feedforward.vx, feedforward.vy).plus(error.times(kpXy));
    double speed = velocity.getNorm();
    double omega = feedforward.omega + kpHeading * angle;

    // 极大的在线增益可能令纠偏溢出，不能把无穷大限幅成一条有效的速度请求。
    if (!Double.isFinite(speed) || !Double.isFinite(omega)) {
      return new ChassisVelocities(velocity.getX(), velocity.getY(), omega);
    }

    var limit = gate.approach();
    double acceleration = limit.maxAccelerationMPSSq();
    double maxSpeed = limit.maxVelocityMPS();

    // 普通门到达容差区时就要满足下一区间的限速。停车门按到终点的距离制动。
    if (exitSpeed < maxSpeed) {
      double distance = pose.getTranslation().getDistance(gate.pose().getTranslation());
      double remaining = Math.max(0, distance - PASS_TOLERANCE_METERS);
      maxSpeed =
          Math.min(maxSpeed, Math.sqrt(exitSpeed * exitSpeed + 2 * acceleration * remaining));
    } else if (clamped && gate.kind() == Kind.SETTLE) {
      maxSpeed = Math.min(maxSpeed, Math.sqrt(2 * acceleration * error.getNorm()));
    }

    if (speed > maxSpeed) {
      velocity = velocity.times(maxSpeed / speed);
    }

    var last = new Translation2d(previous.vx, previous.vy);
    var ramped = MathUtil.slewRateLimit(last, velocity, dt, acceleration);
    double change = limit.maxAngularAccelerationRadPerSecSq() * dt;
    omega = Math.clamp(omega, previous.omega - change, previous.omega + change);
    omega =
        Math.clamp(
            omega, -limit.maxAngularVelocityRadPerSec(), limit.maxAngularVelocityRadPerSec());
    return new ChassisVelocities(ramped.getX(), ramped.getY(), omega);
  }
}
