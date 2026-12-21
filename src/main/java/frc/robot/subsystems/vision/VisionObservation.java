// 相机交给底盘位姿估计器的观测数据：时间、位姿和不确定度。
// 不绑定具体相机厂商；航向辅助观测不额外加权。
package frc.robot.subsystems.vision;

import frc.robot.lib.vision.AprilTagFrame;
import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import org.wpilib.math.geometry.Pose2d;

/** 相机交给底盘位姿估计器的观测数据，不绑定具体相机厂商。 */
public record VisionObservation(
    Pose2d pose,
    double timestampSeconds,
    double xyStdDev,
    double yawStdDev,
    HeadingSource headingSource,
    String source) {

  static VisionObservation fromFrame(AprilTagFrame frame, String camera) {
    var solution = frame.solution();
    var noise = frame.noise();
    return new VisionObservation(
        solution.pose(),
        frame.captureTime(),
        noise.xyStdDev(solution),
        noise.yawStdDev(solution),
        solution.headingSource(),
        camera);
  }

  public boolean hasHeading() {
    return headingSource.independent();
  }
}
