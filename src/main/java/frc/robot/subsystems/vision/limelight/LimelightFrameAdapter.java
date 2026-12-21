// 从一份 Limelight 完整结果中同时取曝光时间、整车位姿和参与解算的标签。
// MegaTag1 已经应用相机安装变换。这里直接使用蓝方整车坐标。
package frc.robot.subsystems.vision.limelight;

import com.limelightvision.LimelightResults;
import frc.robot.lib.vision.AprilTagFrame;
import frc.robot.lib.vision.AprilTagGeometry;
import frc.robot.lib.vision.AprilTagNoise;
import frc.robot.lib.vision.AprilTagSolution;
import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.lib.vision.AprilTagSolution.Status;
import frc.robot.subsystems.vision.VisionIO.CameraFrame;
import java.util.Arrays;
import java.util.Set;
import org.wpilib.math.geometry.Pose3d;

final class LimelightFrameAdapter {
  private static final double MAX_SINGLE_TAG_AMBIGUITY = .20;
  private final Set<Integer> fieldTagIds;
  private final AprilTagNoise noise;

  LimelightFrameAdapter(Set<Integer> fieldTagIds, AprilTagNoise noise) {
    this.fieldTagIds = fieldTagIds;
    this.noise = noise;
  }

  CameraFrame toFrame(LimelightResults result) {
    double received = result.receiveTimestampSeconds;
    double capture = captureTime(result);
    var solution = readMegaTagPose(result, capture);
    var frame =
        new AprilTagFrame(
            0,
            result.frameIndex,
            capture,
            received,
            AprilTagFrame.UNKNOWN_SYNC_AGE,
            solution,
            noise);
    return new CameraFrame(frame, "MEGATAG1");
  }

  private static double captureTime(LimelightResults result) {
    return result.receiveTimestampSeconds
        - (result.captureLatencyMillis + result.targetingLatencyMillis) / 1000;
  }

  private AprilTagSolution readMegaTagPose(LimelightResults result, double capture) {
    if (!result.error.isEmpty()
        || !Double.isFinite(capture)
        || !Double.isFinite(result.captureLatencyMillis)
        || !Double.isFinite(result.targetingLatencyMillis)
        || capture <= 0
        || result.captureLatencyMillis < 0
        || result.targetingLatencyMillis < 0) {
      return AprilTagSolution.rejected(Status.INVALID_DATA);
    }
    // 官方协议用全零位姿表示缺失，即使同一包里有标签也不能用它初始化机器人。
    var pose = result.robotPoseMT1WpiBlue;
    if (!result.hasTarget() || result.reportedTagCount == 0 || pose.equals(Pose3d.ZERO)) {
      return AprilTagSolution.rejected(Status.NO_SOLUTION);
    }
    var used = Arrays.stream(result.fiducialTargets).filter(tag -> tag.fielded).toList();
    int[] ids = used.stream().mapToInt(tag -> tag.fiducialId).toArray();
    if (ids.length != result.reportedTagCount || !AprilTagGeometry.validTags(fieldTagIds, ids)) {
      return AprilTagSolution.rejected(Status.NO_TAGS);
    }
    double distance = result.avgTagDistanceMeters;
    if (!AprilTagGeometry.isFinite(pose) || !Double.isFinite(distance) || distance <= 0) {
      return AprilTagSolution.rejected(Status.INVALID_DATA);
    }
    if (ids.length >= 2) {
      return AprilTagSolution.solved(pose, ids.length, distance, -1, HeadingSource.MULTI_TAG);
    }
    // 仅有设备给出的单标签位姿和歧义，不能推断图像通过了优质角点检查。
    double ambiguity = used.getFirst().ambiguity;
    if (!Double.isFinite(ambiguity) || ambiguity < 0 || ambiguity > MAX_SINGLE_TAG_AMBIGUITY) {
      return AprilTagSolution.rejected(Status.WEAK_SINGLE_TAG);
    }
    return AprilTagSolution.solved(pose, 1, distance, ambiguity, HeadingSource.SINGLE_TAG);
  }
}
