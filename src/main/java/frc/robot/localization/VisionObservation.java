// 定义相机与定位器之间的观测契约，携带时间、位姿及不确定度。
// 契约独立于相机厂商，航向辅助观测不重复提供独立航向权重。
package frc.robot.localization;

import org.wpilib.math.geometry.Pose2d;

/** Camera-independent contract between a vision producer and the drivetrain's pose estimator. */
public record VisionObservation(
    Pose2d pose,
    double timestampSeconds,
    double xyStdDev,
    double yawStdDev,
    boolean hasHeading,
    boolean suitableForInitialization,
    String source) {
  public VisionObservation(
      Pose2d pose,
      double timestampSeconds,
      double xyStdDev,
      double yawStdDev,
      boolean hasHeading,
      boolean suitableForInitialization) {
    this(
        pose,
        timestampSeconds,
        xyStdDev,
        yawStdDev,
        hasHeading,
        suitableForInitialization,
        "legacy");
  }
}
