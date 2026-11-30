// 把轨迹场地速度与位姿误差反馈组合成底盘请求，并记录跟踪误差。
// 最终离散化及轮力由 Drive 的 PathPlanner generator 统一计算。
package frc.robot.commands.auto;

import choreo.trajectory.SwerveSample;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.kinematics.ChassisVelocities;

/** 前馈速度加场地坐标反馈；最终可执行轮力由 generator 负责。 */
public final class TrajectoryFollower {
  private final Drive drive;

  public TrajectoryFollower(Drive drive) {
    this.drive = drive;
  }

  public void accept(SwerveSample sample) {
    var pose = drive.getPose();
    double xError = sample.x - pose.getX();
    double yError = sample.y - pose.getY();
    double headingError = sample.getPose().getRotation().minus(pose.getRotation()).getRadians();
    var feedback =
        new ChassisVelocities(
            DriveConstants.TRANSLATION_KP * xError,
            DriveConstants.TRANSLATION_KP * yError,
            DriveConstants.HEADING_KP * headingError);

    // 反馈与轨迹速度都在场地坐标中合成，再用当前估计朝向转为机器人坐标。
    Logger.recordOutput("Auto/FeedbackVelocity", feedback);
    drive.runVelocity(
        new ChassisVelocities(
                sample.vx + feedback.vx, sample.vy + feedback.vy, sample.omega + feedback.omega)
            .toRobotRelative(pose.getRotation()));
    double course = Math.atan2(sample.vy, sample.vx);

    // 沿轨与横轨误差用于诊断，Choreo 轮力只记录而不叠加输出。
    Logger.recordOutput("Auto/TargetPose", sample.getPose());
    Logger.recordOutput("Auto/TargetVelocity", sample.getChassisSpeeds());
    Logger.recordOutput(
        "Auto/AlongErrorMeters", xError * Math.cos(course) + yError * Math.sin(course));
    Logger.recordOutput(
        "Auto/CrossErrorMeters", -xError * Math.sin(course) + yError * Math.cos(course));
    Logger.recordOutput("Auto/HeadingErrorRadians", headingError);
    Logger.recordOutput("Auto/ChoreoForceX", sample.moduleForcesX());
    Logger.recordOutput("Auto/ChoreoForceY", sample.moduleForcesY());
  }
}
