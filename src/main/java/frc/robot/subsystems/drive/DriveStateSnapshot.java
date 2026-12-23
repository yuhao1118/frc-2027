// 底盘交给 PoseState 的一份估计状态：位姿、速度、最新采样时刻、健康标志和质量。
// 定义在产生它的底盘包内；PoseState 只接收和保存，不参与融合。
package frc.robot.subsystems.drive;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * 底盘估计状态的一次发布；timestamp 是最新轮组采样的时刻，速度是机器人坐标。
 *
 * <p>odometryPose 是只靠轮组和陀螺仪积分出的位姿，用来和融合位姿对照。
 */
public record DriveStateSnapshot(
    Pose2d pose,
    ChassisVelocities velocity,
    double timestamp,
    boolean healthy,
    boolean precise,
    Pose2d odometryPose,
    Quality quality) {
  /** 位姿估计的质量：不可用、只有里程计、已播种、半秒内融合过视觉。 */
  public enum Quality {
    UNAVAILABLE,
    ODOMETRY,
    SEEDED,
    VISION
  }
}
