// 相机交给定位器的观测数据：时间、位姿和不确定度。
// 不绑定具体相机厂商；航向辅助观测不额外加权。
package frc.robot.subsystems.vision;

import org.wpilib.math.geometry.Pose2d;

/** 相机交给定位器的观测数据，不绑定具体相机厂商。 */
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
