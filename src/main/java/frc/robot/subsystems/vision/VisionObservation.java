// 相机交给底盘位姿估计器的观测数据：时间、位姿和不确定度。
// 不绑定具体相机厂商；航向辅助观测不额外加权。
package frc.robot.subsystems.vision;

import org.wpilib.math.geometry.Pose2d;

/** 相机交给底盘位姿估计器的观测数据，不绑定具体相机厂商。 */
public record VisionObservation(
    Pose2d pose,
    double timestampSeconds,
    double xyStdDev,
    double yawStdDev,
    HeadingSource headingSource,
    String source) {

  /** 历史辅助只提供平移。普通独立解可以修正航向，优质单标签与多标签还可以累计确认。 */
  public enum HeadingSource {
    ASSISTED,
    SINGLE_TAG,
    QUALIFIED_SINGLE_TAG,
    MULTI_TAG
  }

  public boolean hasHeading() {
    return headingSource != HeadingSource.ASSISTED;
  }
}
