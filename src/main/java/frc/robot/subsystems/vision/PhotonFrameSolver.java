// 为真实与仿真 PhotonVision 共用标签位姿解算策略。
// 单标签使用曝光时刻历史朝向辅助，只产生独立平移观测。
package frc.robot.subsystems.vision;

import frc.robot.config.RobotProfile.Camera;
import java.util.Optional;
import java.util.function.DoubleFunction;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.*;

/** 真实/仿真共用解算器；航向辅助的单标签估计只有平移。 */
public final class PhotonFrameSolver {
  private final Camera camera;
  private final PhotonPoseEstimator estimator;
  private final DoubleFunction<Optional<Rotation2d>> heading;

  public PhotonFrameSolver(
      Camera camera, Field field, DoubleFunction<Optional<Rotation2d>> heading) {
    this.camera = camera;
    this.heading = heading;
    estimator = new PhotonPoseEstimator(field, transform(camera));
  }

  public static Transform3d transform(Camera c) {
    return new Transform3d(c.x(), c.y(), c.z(), new Rotation3d(c.roll(), c.pitch(), c.yaw()));
  }

  public CameraFrame solve(PhotonPipelineResult result) {
    double time = result.getTimestampSeconds();
    var estimate = estimator.estimateCoprocMultiTagPose(result);
    boolean independent = estimate.isPresent();
    String strategy = "MultiTag";

    // 多标签优先；缺失时用历史朝向辅助，单标签航向不加强陀螺估计。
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

    // 未解出位姿的帧仍保留身份与时间，由统一筛选以 NoTags 拒绝。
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
