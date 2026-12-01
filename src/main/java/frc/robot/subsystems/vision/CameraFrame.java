// 相机解算帧：保存完整位姿、时间和质量，并检查可用性。
// 位姿用固定蓝方坐标，角度为弧度，帧字段可完整记录回放。
// Solver 把 PhotonVision 原始结果解算成帧，真实与仿真共用。
package frc.robot.subsystems.vision;

import com.google.gson.Gson;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import java.util.HashSet;
import java.util.Optional;
import java.util.function.DoubleFunction;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

/** 固定蓝方坐标的完整相机解算帧；角度均为弧度。 */
public record CameraFrame(
    String camera,
    long sequence,
    double captureTime,
    double publishTime,
    double timeSyncAge,
    double x,
    double y,
    double z,
    double roll,
    double pitch,
    double yaw,
    int[] tagIds,
    double distance,
    double ambiguity,
    boolean independentHeading,
    String solve) {

  // 帧质量阈值是示例值，需结合相机安装与实际场地验收。
  static final double MAX_CAPTURE_AGE_SECONDS = .4;
  static final double FUTURE_TOLERANCE_SECONDS = .005;
  static final double MAX_TIME_SYNC_AGE_SECONDS = 5;
  static final double MAX_TAG_DISTANCE_METERS = 6;
  static final double MAX_SINGLE_TAG_DISTANCE_METERS = 4;
  static final double MAX_SINGLE_TAG_AMBIGUITY = .2;

  public CameraFrame {
    if (camera == null || camera.isBlank() || tagIds == null || solve == null) {
      throw new IllegalArgumentException("Incomplete camera frame");
    }
    tagIds = tagIds.clone();
  }

  @Override
  public int[] tagIds() {
    return tagIds.clone();
  }

  public Pose2d pose() {
    return new Pose2d(x, y, new Rotation2d(yaw));
  }

  public String json() {
    return new Gson().toJson(this);
  }

  public static CameraFrame fromJson(String json) {
    CameraFrame frame;
    try {
      frame = new Gson().fromJson(json, CameraFrame.class);
    } catch (RuntimeException e) {
      // Gson record 适配器会把构造器拒绝包装成 RuntimeException，只捕获这一次解析。
      throw new IllegalArgumentException("Invalid camera frame", e);
    }
    if (frame == null) {
      throw new IllegalArgumentException("Missing camera frame");
    }
    return frame;
  }

  /** 按曝光、时间同步、标签与位姿质量逐项判定；空串表示通过。 */
  public String rejection(VisionField field, double now) {
    for (double value :
        new double[] {
          captureTime, publishTime, timeSyncAge, x, y, z, roll, pitch, yaw, distance, ambiguity
        }) {
      if (!Double.isFinite(value)) {
        return "NonFinite";
      }
    }

    if (captureTime > now + FUTURE_TOLERANCE_SECONDS
        || now - captureTime > MAX_CAPTURE_AGE_SECONDS
        || publishTime < captureTime
        || publishTime > now + FUTURE_TOLERANCE_SECONDS) {
      return "TimestampOutOfRange";
    }
    if (timeSyncAge < 0 || timeSyncAge > MAX_TIME_SYNC_AGE_SECONDS) {
      return "TimeSyncUnavailable";
    }

    if (tagIds.length == 0) {
      return "NoTags";
    }
    var unique = new HashSet<Integer>();
    for (int id : tagIds) {
      if (!field.tagIds().contains(id) || !unique.add(id)) {
        return "UnknownOrDuplicateTag";
      }
    }

    if (Math.abs(z) > .3
        || Math.abs(roll) > Math.toRadians(20)
        || Math.abs(pitch) > Math.toRadians(20)) {
      return "NonPlanarPose";
    }
    if (x < -.5 || y < -.5 || x > field.length() + .5 || y > field.width() + .5) {
      return "OutsideField";
    }
    if (distance <= 0 || distance > MAX_TAG_DISTANCE_METERS) {
      return "TooFar";
    }
    if (ambiguity < 0 || ambiguity > 1) {
      return "InvalidAmbiguity";
    }
    if (tagIds.length == 1
        && (ambiguity > MAX_SINGLE_TAG_AMBIGUITY || distance > MAX_SINGLE_TAG_DISTANCE_METERS)) {
      return "WeakSingleTag";
    }
    return "";
  }

  public double xyStdDev() {
    return Math.max(.02, .02 * distance * distance / tagIds.length);
  }

  public double yawStdDev() {
    return Math.max(.04, .08 * distance * distance / tagIds.length);
  }

  /** 相机外参（m/rad）转 Transform3d。 */
  static Transform3d cameraTransform(Camera c) {
    return new Transform3d(c.x(), c.y(), c.z(), new Rotation3d(c.roll(), c.pitch(), c.yaw()));
  }

  /** 把 PhotonVision 原始结果解算成相机帧；真实与仿真共用。 */
  static final class Solver {
    private final Camera camera;
    private final PhotonPoseEstimator estimator;
    private final DoubleFunction<Optional<Rotation2d>> heading;

    Solver(Camera camera, Field field, DoubleFunction<Optional<Rotation2d>> heading) {
      this.camera = camera;
      this.heading = heading;
      estimator = new PhotonPoseEstimator(field, cameraTransform(camera));
    }

    CameraFrame solve(PhotonPipelineResult result) {
      double time = result.getTimestampSeconds();
      var estimate = estimator.estimateCoprocMultiTagPose(result);
      boolean independent = estimate.isPresent();
      String strategy = "MultiTag";

      // 多标签优先；缺失时用曝光时刻的历史航向辅助，单标签航向不加强陀螺估计。
      if (estimate.isEmpty()) {
        var exposureHeading = heading.apply(time);
        if (exposureHeading.isPresent()) {
          estimator.resetHeadingData(time, exposureHeading.get());
          estimate = estimator.estimatePnpDistanceTrigSolvePose(result);
          strategy = "HeadingAssistedSingleTag";
        } else {
          estimate = estimator.estimateLowestAmbiguityPose(result);
          strategy = "LowestAmbiguity";
        }
      }

      var targets = estimate.map(e -> e.targetsUsed).orElseGet(result::getTargets);
      var ids = targets.stream().mapToInt(t -> t.getFiducialId()).toArray();
      double distance =
          targets.stream()
              .mapToDouble(t -> t.getBestCameraToTarget().getTranslation().getNorm())
              .average()
              .orElse(0);
      double ambiguity =
          targets.stream().mapToDouble(t -> Math.max(0, t.getPoseAmbiguity())).max().orElse(1);
      Pose3d solvedPose = estimate.map(e -> e.estimatedPose).orElse(Pose3d.ZERO);

      // 没解出位姿的帧仍保留身份和时间，由筛选以 NoTags 拒绝。
      if (estimate.isEmpty()) {
        ids = new int[0];
      }
      return new CameraFrame(
          camera.name(),
          result.metadata.sequenceID,
          time,
          result.metadata.publishTimestampNanos / 1e9,
          result.metadata.timeSinceLastPong / 1e9,
          solvedPose.getX(),
          solvedPose.getY(),
          solvedPose.getZ(),
          solvedPose.getRotation().getX(),
          solvedPose.getRotation().getY(),
          solvedPose.getRotation().getZ(),
          ids,
          distance,
          ambiguity,
          independent,
          strategy);
    }
  }
}
