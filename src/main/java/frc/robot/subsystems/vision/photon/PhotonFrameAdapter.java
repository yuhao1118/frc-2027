// 每台相机独立把 PhotonVision 原始结果解成一张可回放的观测。
// 真实与仿真按同一顺序尝试联合解、地面约束、单标签 PnP 和航向辅助。
package frc.robot.subsystems.vision.photon;

import frc.robot.field.FieldGeometry;
import frc.robot.lib.vision.AprilTagFrame;
import frc.robot.lib.vision.AprilTagGeometry;
import frc.robot.lib.vision.AprilTagNoise;
import frc.robot.lib.vision.AprilTagSolution;
import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.lib.vision.AprilTagSolution.Status;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.VisionIO.CameraFrame;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.numbers.N8;

final class PhotonFrameAdapter {
  /** PhotonVision 内参；矩阵来自 PhotonCamera.getCameraMatrix/getDistCoeffs 的 NT 读取。 */
  record CameraCalibration(Matrix<N3, N3> cameraMatrix, Matrix<N8, N1> distCoeffs) {}

  // 单标签独立确认用的训练初值。面积单位为整张图的百分比。
  private static final double MAX_SINGLE_TAG_AMBIGUITY = .20;
  private static final double MAX_QUALIFIED_AMBIGUITY = .10;
  private static final double MIN_AREA_PERCENT = .20;
  private static final double MAX_DISTANCE_METERS = 2.5;
  private static final double MAX_HEIGHT_METERS = .20;
  private static final double MAX_TILT_RADIANS = Math.toRadians(15);
  private static final double MAX_SEED_OFFSET_METERS = .15;
  private static final double MAX_SEED_YAW_ERROR_RADIANS = Math.toRadians(5);

  private record Seed(PhotonTrackedTarget target, Pose3d pose) {}

  private enum Method {
    MULTITAG,
    FREE_HEADING_SINGLE_TAG,
    QUALIFIED_SINGLE_TAG_PNP,
    CONSTRAINED,
    SINGLE_TAG_PNP,
    HEADING_ASSISTED_SINGLE_TAG,
    NO_SOLUTION
  }

  private record Estimate(
      Pose3d pose, List<PhotonTrackedTarget> targets, Method method, double ambiguity) {}

  private final Transform3d robotToCamera;
  private final AprilTagNoise noise;
  private final Field field;
  private final PhotonPoseEstimator estimator;
  private final DoubleFunction<Optional<Rotation2d>> heading;
  private final Supplier<Optional<CameraCalibration>> calibration;
  private final Set<Integer> fieldTagIds;

  PhotonFrameAdapter(
      Camera camera,
      Field field,
      DoubleFunction<Optional<Rotation2d>> heading,
      Supplier<Optional<CameraCalibration>> calibration) {
    robotToCamera = camera.robotToCamera();
    noise = camera.noise();
    this.field = field;
    this.heading = heading;
    this.calibration = calibration;
    estimator = new PhotonPoseEstimator(field, robotToCamera);
    fieldTagIds = FieldGeometry.tagIds(field);
  }

  /** 每张照片只交付一个解。无解也保留相机序号和时间，便于回放时解释拒绝原因。 */
  CameraFrame toFrame(PhotonPipelineResult result) {
    double capture = result.getTimestampSeconds();
    var estimate = solvePose(result);
    var frame =
        new AprilTagFrame(
            0,
            result.metadata.sequenceID,
            capture,
            result.metadata.publishTimestampNanos / 1e9,
            result.metadata.timeSinceLastPong / 1e9,
            solution(estimate),
            noise);
    return new CameraFrame(frame, estimate.method().name());
  }

  private Estimate solvePose(PhotonPipelineResult result) {
    var multi = estimator.estimateCoprocMultiTagPose(result);
    if (multi.isPresent()) {
      var solution = multi.get();
      return new Estimate(solution.estimatedPose, solution.targetsUsed, Method.MULTITAG, -1);
    }

    var seed = pickSeed(result);
    if (seed != null) {
      var solution = solveFromSeed(result, seed);
      if (solution != null) {
        return solution;
      }
    }

    var assisted = solveWithHistoricalHeading(result);
    if (assisted != null) {
      return assisted;
    }
    return new Estimate(Pose3d.ZERO, List.of(), Method.NO_SOLUTION, -1);
  }

  /** 同一个单标签 PnP 既是地面解的起点，也是地面解失败时的备选。 */
  private Estimate solveFromSeed(PhotonPipelineResult result, Seed seed) {
    boolean validCorners = hasValidCorners(result);
    boolean qualified = result.getTargets().size() == 1 && validCorners && qualifies(seed);
    if (validCorners) {
      var constrained = tryConstrained(result, seed, qualified);
      if (constrained != null) {
        return constrained;
      }
    }

    double ambiguity = seed.target().getPoseAmbiguity();
    if (ambiguity > MAX_SINGLE_TAG_AMBIGUITY) {
      return null;
    }
    var strategy = Method.SINGLE_TAG_PNP;
    if (qualified) {
      strategy = Method.QUALIFIED_SINGLE_TAG_PNP;
    }
    return new Estimate(seed.pose(), List.of(seed.target()), strategy, ambiguity);
  }

  /** 优质单标签允许自由求车头角，其他地面解需要历史航向。 */
  private Estimate tryConstrained(PhotonPipelineResult result, Seed seed, boolean freeHeading) {
    var calibrationData = calibration.get();
    if (calibrationData.isEmpty()) {
      return null;
    }
    var calib = calibrationData.get();
    double time = result.getTimestampSeconds();
    var strategy = Method.CONSTRAINED;
    double headingWeight = 1;
    if (freeHeading) {
      // 当前 PhotonVision 即使自由求解也读取航向缓冲。只提供本帧视觉初值，权重为零。
      estimator.resetHeadingData(time, seed.pose().getRotation().toRotation2d());
      headingWeight = 0;
      strategy = Method.FREE_HEADING_SINGLE_TAG;
    } else {
      var historical = heading.apply(time);
      if (historical.isEmpty()) {
        return null;
      }
      estimator.resetHeadingData(time, historical.get());
    }
    var constrained =
        estimator.estimateConstrainedSolvepnpPose(
            result,
            calib.cameraMatrix(),
            calib.distCoeffs(),
            seed.pose(),
            freeHeading,
            headingWeight);
    if (constrained.isEmpty()) {
      return null;
    }
    var solution = constrained.get();
    if (freeHeading && !consistentWithSeed(solution.estimatedPose, seed.pose())) {
      return null;
    }
    return new Estimate(
        solution.estimatedPose, solution.targetsUsed, strategy, seed.target().getPoseAmbiguity());
  }

  /** 完整解不可靠时，借曝光时刻的车头角和目标距离估算平移。 */
  private Estimate solveWithHistoricalHeading(PhotonPipelineResult result) {
    double time = result.getTimestampSeconds();
    var historical = heading.apply(time);
    if (historical.isEmpty()) {
      return null;
    }
    estimator.resetHeadingData(time, historical.get());
    var assisted = estimator.estimatePnpDistanceTrigSolvePose(result);
    if (assisted.isEmpty()) {
      return null;
    }
    var best = result.getBestTarget();
    double ambiguity = -1;
    if (best != null) {
      ambiguity = best.getPoseAmbiguity();
    }
    var solution = assisted.get();
    return new Estimate(
        solution.estimatedPose,
        solution.targetsUsed,
        Method.HEADING_ASSISTED_SINGLE_TAG,
        ambiguity);
  }

  /** 已知且位姿有效的目标中，优先低歧义，平手取 ID 较小者。 */
  private Seed pickSeed(PhotonPipelineResult result) {
    Seed best = null;
    for (var target : result.getTargets()) {
      double ambiguity = target.getPoseAmbiguity();
      if (!fieldTagIds.contains(target.getFiducialId())
          || !Double.isFinite(ambiguity)
          || ambiguity < 0) {
        continue;
      }
      var pose = singleTagPose(target);
      if (!AprilTagGeometry.isFinite(pose)) {
        continue;
      }
      if (best == null
          || ambiguity < best.target().getPoseAmbiguity()
          || (ambiguity == best.target().getPoseAmbiguity()
              && target.getFiducialId() < best.target().getFiducialId())) {
        best = new Seed(target, pose);
      }
    }
    return best;
  }

  /** 每个参与地面解的目标都需要四个有限角点。 */
  private boolean hasValidCorners(PhotonPipelineResult result) {
    for (var target : result.getTargets()) {
      if (!fieldTagIds.contains(target.getFiducialId())) {
        continue;
      }
      var corners = target.getDetectedCorners();
      if (corners == null || corners.size() != 4) {
        return false;
      }
      for (var corner : corners) {
        if (!Double.isFinite(corner.x) || !Double.isFinite(corner.y)) {
          return false;
        }
      }
    }
    return true;
  }

  private boolean qualifies(Seed seed) {
    var target = seed.target();
    var transform = target.getBestCameraToTarget();
    double distance = transform.getTranslation().getNorm();
    return target.getPoseAmbiguity() <= MAX_QUALIFIED_AMBIGUITY
        && target.getArea() >= MIN_AREA_PERCENT
        && target.getArea() <= 100
        && transform.getX() > 0
        && distance <= MAX_DISTANCE_METERS
        && formsQuadrilateral(target)
        && nearGroundOnField(seed.pose());
  }

  // 四个顶点顺次转向应一致，排除重合、共线和自交。
  private static boolean formsQuadrilateral(PhotonTrackedTarget target) {
    var corners = target.getDetectedCorners();
    double direction = 0;
    for (int i = 0; i < 4; i++) {
      var a = corners.get(i);
      var b = corners.get((i + 1) % 4);
      var c = corners.get((i + 2) % 4);
      double cross = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
      if (!Double.isFinite(cross) || cross == 0 || (i > 0 && Math.signum(cross) != direction)) {
        return false;
      }
      direction = Math.signum(cross);
    }
    return true;
  }

  private boolean nearGroundOnField(Pose3d pose) {
    return FieldGeometry.contains(field, pose.getX(), pose.getY(), 0)
        && Math.abs(pose.getZ()) <= MAX_HEIGHT_METERS
        && Math.abs(pose.getRotation().getX()) <= MAX_TILT_RADIANS
        && Math.abs(pose.getRotation().getY()) <= MAX_TILT_RADIANS;
  }

  private boolean consistentWithSeed(Pose3d pose, Pose3d seed) {
    if (!AprilTagGeometry.isFinite(pose) || !nearGroundOnField(pose)) {
      return false;
    }
    var delta = pose.toPose2d().minus(seed.toPose2d());
    return delta.getTranslation().getNorm() <= MAX_SEED_OFFSET_METERS
        && Math.abs(delta.getRotation().getRadians()) <= MAX_SEED_YAW_ERROR_RADIANS;
  }

  /** 单标签 PnP 位姿：标签场地位姿经 cameraToTarget 与相机外参反推。 */
  private Pose3d singleTagPose(PhotonTrackedTarget tag) {
    var tagPose = field.getTagPose(tag.getFiducialId()).orElseThrow();
    return AprilTagGeometry.robotPose(tagPose, tag.getBestCameraToTarget(), robotToCamera);
  }

  /** 将最终选中的算法转换为航向证据。历史辅助即使看见多个标签，也只提供平移。 */
  private AprilTagSolution solution(Estimate estimate) {
    if (estimate.method() == Method.NO_SOLUTION) {
      return AprilTagSolution.rejected(Status.NO_SOLUTION);
    }
    int[] ids = estimate.targets().stream().mapToInt(PhotonTrackedTarget::getFiducialId).toArray();
    if (!AprilTagGeometry.validTags(fieldTagIds, ids)) {
      return AprilTagSolution.rejected(Status.NO_TAGS);
    }
    HeadingSource source =
        switch (estimate.method()) {
          case MULTITAG -> HeadingSource.MULTI_TAG;
          case FREE_HEADING_SINGLE_TAG, QUALIFIED_SINGLE_TAG_PNP ->
              HeadingSource.QUALIFIED_SINGLE_TAG;
          case SINGLE_TAG_PNP -> HeadingSource.SINGLE_TAG;
          case CONSTRAINED, HEADING_ASSISTED_SINGLE_TAG -> HeadingSource.ASSISTED;
          case NO_SOLUTION -> HeadingSource.NONE;
        };
    if (ids.length == 1 && source == HeadingSource.MULTI_TAG) {
      source = HeadingSource.SINGLE_TAG;
    }
    double distance =
        estimate.targets().stream()
            .mapToDouble(target -> target.getBestCameraToTarget().getTranslation().getNorm())
            .average()
            .orElseThrow();
    return AprilTagSolution.solved(
        estimate.pose(), ids.length, distance, estimate.ambiguity(), source);
  }
}
