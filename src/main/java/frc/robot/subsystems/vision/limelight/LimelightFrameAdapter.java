// 从一份 Limelight 完整结果中同时取曝光时间、整车位姿和参与解算的标签。
// MegaTag1 已经应用相机安装变换。这里直接使用场地中心整车坐标。
package frc.robot.subsystems.vision.limelight;

import frc.robot.field.FieldGeometry;
import frc.robot.lib.vision.AprilTagFrame;
import frc.robot.lib.vision.AprilTagGeometry;
import frc.robot.lib.vision.AprilTagNoise;
import frc.robot.lib.vision.AprilTagSolution;
import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.lib.vision.AprilTagSolution.Status;
import frc.robot.subsystems.vision.SingleTagQuality;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.VisionIO.CameraFrame;
import java.util.Arrays;
import java.util.Set;
import org.wpilib.drivers.vision.limelight.FiducialTarget;
import org.wpilib.drivers.vision.limelight.LimelightResults;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

final class LimelightFrameAdapter {
  private final Field field;
  private final Transform3d robotToCamera;
  private final Set<Integer> fieldTagIds;
  private final AprilTagNoise noise;

  LimelightFrameAdapter(Camera camera, Field field) {
    this.field = field;
    fieldTagIds = FieldGeometry.tagIds(field);
    robotToCamera = camera.robotToCamera();
    noise = camera.noise();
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
    boolean validTime = Double.isFinite(capture) && capture > 0;
    boolean validCaptureLatency =
        Double.isFinite(result.captureLatencyMillis) && result.captureLatencyMillis >= 0;
    boolean validTargetingLatency =
        Double.isFinite(result.targetingLatencyMillis) && result.targetingLatencyMillis >= 0;

    if (!result.error.isEmpty() || !validTime || !validCaptureLatency || !validTargetingLatency) {
      return AprilTagSolution.rejected(Status.INVALID_DATA);
    }

    // 场地中心朝 +X 的解本身就是零位姿。仅当同帧各表示全为零时判为缺失。
    var pose = result.robotPoseMT1;

    boolean missing =
        pose.equals(Pose3d.ZERO)
            && result.robotPoseMT1WpiBlue.equals(Pose3d.ZERO)
            && result.robotPoseMT1WpiRed.equals(Pose3d.ZERO);
    if (!result.hasTarget() || result.reportedTagCount == 0 || missing) {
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

    var target = used.getFirst();
    double ambiguity = target.ambiguity;

    if (!SingleTagQuality.reliableAmbiguity(ambiguity)) {
      return AprilTagSolution.rejected(Status.WEAK_SINGLE_TAG);
    }

    var source = HeadingSource.SINGLE_TAG;

    if (result.fiducialTargets.length == 1 && qualifies(result, target)) {
      source = HeadingSource.QUALIFIED_SINGLE_TAG;
    }

    return AprilTagSolution.solved(pose, 1, distance, ambiguity, source);
  }

  private boolean qualifies(LimelightResults result, FiducialTarget target) {
    var robotPose = result.robotPoseMT1;

    // 在 WPILib 坐标下检查标签是否在镜头前方。外参只用于检查，不修改整车位姿。
    var cameraPose = robotPose.transformBy(robotToCamera);
    var tagPose = field.getTagPose(target.fiducialId).orElseThrow();
    return tagPose.relativeTo(cameraPose).getX() > 0
        && SingleTagQuality.qualifies(
            field,
            robotPose,
            target.ambiguity,
            target.targetAreaPercent,
            result.avgTagDistanceMeters,
            target.corners);
  }
}
