// 三种目标都按当前位姿和一个场地参考求速度。静止目标的参考速度自然为零。
// 先叠加位姿纠偏，再按区间速度和底盘加速度限幅，平移保留合速度方向。
package frc.robot.pathplanning.follower;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

public record PoseController(double kpXy, double kpHeading) {
  public ChassisVelocities calculate(
      Pose2d pose,
      PathPlannerTrajectoryState target,
      ChassisVelocities previous,
      PathConstraints limits,
      double maxSpeed,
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

    if (speed > maxSpeed) {
      velocity = velocity.times(maxSpeed / speed);
    }

    var ramped =
        MathUtil.slewRateLimit(
            new Translation2d(previous.vx, previous.vy),
            velocity,
            dt,
            limits.maxAccelerationMPSSq());
    double change = limits.maxAngularAccelerationRadPerSecSq() * dt;
    omega = Math.clamp(omega, previous.omega - change, previous.omega + change);
    omega =
        Math.clamp(
            omega, -limits.maxAngularVelocityRadPerSec(), limits.maxAngularVelocityRadPerSec());
    return new ChassisVelocities(ramped.getX(), ramped.getY(), omega);
  }
}
