// 相机解算观测：保存完整位姿、时间和质量，并检查可用性。
// 固定大小结构体，作为 AdvantageKit 回放边界直接记录，不经 Gson。
// 位姿用固定蓝方坐标，角度为弧度；Solver 把 PhotonVision 原始结果解算成观测。
package frc.robot.subsystems.vision;

import frc.robot.field.FieldGeometry;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.VisionObservation.HeadingSource;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.numbers.N8;

/** 固定蓝方坐标的相机解算观测；角度均为弧度，可作为结构化回放输入。 */
public record FrameObservation(
    int cameraIndex,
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
    int tagCount,
    double distance,
    double ambiguity,
    boolean independentHeading,
    SolveStrategy solve) {

  /** 枚举序号供旧日志恢复，只能向末尾追加。LOWEST_AMBIGUITY 仅用于回放。 */
  public enum SolveStrategy {
    MULTITAG,
    HEADING_ASSISTED_SINGLE_TAG,
    LOWEST_AMBIGUITY,
    SINGLE_TAG_PNP,
    NO_SOLUTION,
    CONSTRAINED,
    FREE_HEADING_SINGLE_TAG,
    QUALIFIED_SINGLE_TAG_PNP
  }

  // 帧质量阈值：未来容差与单标签歧义沿用 PhotonVision 建议，解算高度按 6328 经验值。
  // 普通融合按距离降权，优质单标签的额外门槛在 Solver 内检查。
  static final double FUTURE_TOLERANCE_SECONDS = .005;
  static final double MAX_SINGLE_TAG_AMBIGUITY = .2;
  static final double MIN_SOLVE_HEIGHT_METERS = -.5;
  static final double MAX_SOLVE_HEIGHT_METERS = 1.0;

  // 视觉标准差是融合权重（非误差保证）：随 距离²/Tag数 增长，下限防止近距离过信任。
  static final double VISION_XY_BASE_STD_METERS = .05;
  static final double VISION_XY_STD_FLOOR_METERS = .03;
  static final double VISION_YAW_BASE_STD_RADIANS = .15;
  static final double VISION_YAW_STD_FLOOR_RADIANS = .05;

  /** 重建带全局相机索引的观测，供 VisionIOGroup 拼接时偏移本地索引。 */
  public FrameObservation withCameraIndex(int cameraIndex) {
    return new FrameObservation(
        cameraIndex,
        sequence,
        captureTime,
        publishTime,
        timeSyncAge,
        x,
        y,
        z,
        roll,
        pitch,
        yaw,
        tagCount,
        distance,
        ambiguity,
        independentHeading,
        solve);
  }

  public Pose2d pose() {
    return new Pose2d(x, y, new Rotation2d(yaw));
  }

  /** 以曝光帧自身的策略区分确认资格。旧的单标签记录没有面积等证据，只参与融合。 */
  VisionObservation toObservation(String source) {
    HeadingSource heading = HeadingSource.ASSISTED;
    if (independentHeading) {
      heading = HeadingSource.SINGLE_TAG;
      if (solve == SolveStrategy.MULTITAG && tagCount >= 2) {
        heading = HeadingSource.MULTI_TAG;
      } else if (tagCount == 1
          && (solve == SolveStrategy.FREE_HEADING_SINGLE_TAG
              || solve == SolveStrategy.QUALIFIED_SINGLE_TAG_PNP)) {
        heading = HeadingSource.QUALIFIED_SINGLE_TAG;
      }
    }
    return new VisionObservation(pose(), captureTime, xyStdDev(), yawStdDev(), heading, source);
  }

  /** 按数据合法性、时间顺序与位姿质量逐项判定；空串表示通过。 */
  public String rejection(Field field, double now) {
    for (double value :
        new double[] {
          captureTime, publishTime, timeSyncAge, x, y, z, roll, pitch, yaw, distance, ambiguity
        }) {
      if (!Double.isFinite(value)) {
        return "NonFinite";
      }
    }

    // 时间顺序：曝光不能超前当前时刻，发布不能早于曝光。过期帧由定位历史范围自然丢弃。
    if (captureTime > now + FUTURE_TOLERANCE_SECONDS || publishTime < captureTime) {
      return "TimestampOutOfRange";
    }

    // 求解失败保留身份与时间，按无解拒绝；未知或重复标签的帧以 tagCount=0 交付，按 NoTags 拒绝。
    if (solve == SolveStrategy.NO_SOLUTION) {
      return "NoSolution";
    }
    if (tagCount == 0) {
      return "NoTags";
    }

    // 解算高度按 6328 经验值约束；roll/pitch 不另设倾斜门槛。
    if (z < MIN_SOLVE_HEIGHT_METERS || z > MAX_SOLVE_HEIGHT_METERS) {
      return "NonPlanarPose";
    }
    if (!FieldGeometry.contains(field, x, y, .5)) {
      return "OutsideField";
    }
    // 单标签歧义只约束旧 LOWEST_AMBIGUITY 帧；可靠完整单标签已通过阈值，历史航向辅助与 Constrained
    // 地面约束解不因完整 PnP 歧义高而被通用门槛误拒。多标签不检查单标签歧义。
    if (tagCount == 1
        && solve != SolveStrategy.SINGLE_TAG_PNP
        && solve != SolveStrategy.HEADING_ASSISTED_SINGLE_TAG
        && solve != SolveStrategy.CONSTRAINED
        && ambiguity > MAX_SINGLE_TAG_AMBIGUITY) {
      return "WeakSingleTag";
    }
    return "";
  }

  public double xyStdDev() {
    return Math.max(
        VISION_XY_STD_FLOOR_METERS, VISION_XY_BASE_STD_METERS * distance * distance / tagCount);
  }

  public double yawStdDev() {
    return Math.max(
        VISION_YAW_STD_FLOOR_RADIANS, VISION_YAW_BASE_STD_RADIANS * distance * distance / tagCount);
  }

  /** 相机外参（m/rad）转 Transform3d。 */
  static Transform3d cameraTransform(Camera c) {
    return new Transform3d(c.x(), c.y(), c.z(), new Rotation3d(c.roll(), c.pitch(), c.yaw()));
  }

  /** PhotonVision 内参；矩阵来自 PhotonCamera.getCameraMatrix/getDistCoeffs 的 NT 读取。 */
  public record CameraCalibration(Matrix<N3, N3> cameraMatrix, Matrix<N8, N1> distCoeffs) {}

  /** 把 PhotonVision 原始结果解算成相机观测；真实与仿真共用。 */
  static final class Solver {
    // 单标签独立确认用的训练初值。面积单位为整张图的百分比。
    private static final double MAX_QUALIFIED_AMBIGUITY = .10;
    private static final double MIN_AREA_PERCENT = .20;
    private static final double MAX_DISTANCE_METERS = 2.5;
    private static final double MAX_HEIGHT_METERS = .20;
    private static final double MAX_TILT_RADIANS = Math.toRadians(15);
    private static final double MAX_SEED_OFFSET_METERS = .15;
    private static final double MAX_SEED_YAW_ERROR_RADIANS = Math.toRadians(5);

    private record Seed(PhotonTrackedTarget target, Pose3d pose) {}

    private final Camera camera;
    private final Field field;
    private final PhotonPoseEstimator estimator;
    private final DoubleFunction<Optional<Rotation2d>> heading;
    private final Supplier<Optional<CameraCalibration>> calibration;
    private final Set<Integer> fieldTagIds;

    Solver(
        Camera camera,
        Field field,
        DoubleFunction<Optional<Rotation2d>> heading,
        Supplier<Optional<CameraCalibration>> calibration) {
      this.camera = camera;
      this.field = field;
      this.heading = heading;
      this.calibration = calibration;
      estimator = new PhotonPoseEstimator(field, cameraTransform(camera));
      fieldTagIds = FieldGeometry.tagIds(field);
    }

    FrameObservation solve(PhotonPipelineResult result) {
      double time = result.getTimestampSeconds();

      // 1. 多标签联合解优先；成功即独立视觉航向，不被 Constrained 覆盖。
      var multitag = estimator.estimateCoprocMultiTagPose(result);
      if (multitag.isPresent()) {
        return frame(
            result,
            time,
            multitag.get().estimatedPose,
            multitag.get().targetsUsed,
            SolveStrategy.MULTITAG,
            -1,
            true);
      }

      // 2. 同一目标的原始 PnP 既作地面解初值，也供地面解失败时回退。
      var seed = pickSeed(result);
      if (seed != null) {
        boolean validCorners = hasValidCorners(result);
        boolean qualified = result.getTargets().size() == 1 && validCorners && qualifies(seed);
        if (validCorners) {
          var constrained = tryConstrained(result, seed, qualified);
          if (constrained != null) {
            return constrained;
          }
        }

        // 3. 单标签完整解仍有独立航向，只有通过全部质量检查的目标才能累计确认。
        if (seed.target().getPoseAmbiguity() <= MAX_SINGLE_TAG_AMBIGUITY) {
          var strategy = SolveStrategy.SINGLE_TAG_PNP;
          if (qualified) {
            strategy = SolveStrategy.QUALIFIED_SINGLE_TAG_PNP;
          }
          return frame(
              result,
              time,
              seed.pose(),
              List.of(seed.target()),
              strategy,
              seed.target().getPoseAmbiguity(),
              true);
        }
      }

      // 4. 历史航向辅助：完整单标签不可靠时，用曝光时刻历史航向加最佳目标距离/角度求平移，
      //    yaw 取历史航向，仅融合平移。辅助前库内已校验目标 ID 与标签位姿。
      var exposureHeading = heading.apply(time);
      if (exposureHeading.isPresent()) {
        estimator.resetHeadingData(time, exposureHeading.get());
        var assisted = estimator.estimatePnpDistanceTrigSolvePose(result);
        if (assisted.isPresent()) {
          var best = result.getBestTarget();
          double ambiguity = best != null ? best.getPoseAmbiguity() : -1;
          return frame(
              result,
              time,
              assisted.get().estimatedPose,
              assisted.get().targetsUsed,
              SolveStrategy.HEADING_ASSISTED_SINGLE_TAG,
              ambiguity,
              false);
        }
      }

      // 5. 无解：保留身份与时间，由 rejection 以 NoSolution 拒绝；不产生仅含历史航向的视觉帧。
      return frame(result, time, Pose3d.ZERO, List.of(), SolveStrategy.NO_SOLUTION, -1, false);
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
        if (!isFinite(pose)) {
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

    private FrameObservation tryConstrained(
        PhotonPipelineResult result, Seed seed, boolean freeHeading) {
      var calibrationData = calibration.get();
      if (calibrationData.isEmpty()) {
        return null;
      }
      var calib = calibrationData.get();
      double time = result.getTimestampSeconds();
      var strategy = SolveStrategy.CONSTRAINED;
      double headingWeight = 1;
      if (freeHeading) {
        // 当前 PhotonVision 即使自由求解也读取航向缓冲。只提供本帧视觉初值，权重为零。
        estimator.resetHeadingData(time, seed.pose().getRotation().toRotation2d());
        headingWeight = 0;
        strategy = SolveStrategy.FREE_HEADING_SINGLE_TAG;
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
      return frame(
          result,
          time,
          solution.estimatedPose,
          solution.targetsUsed,
          strategy,
          seed.target().getPoseAmbiguity(),
          freeHeading);
    }

    private boolean consistentWithSeed(Pose3d pose, Pose3d seed) {
      if (!isFinite(pose) || !nearGroundOnField(pose)) {
        return false;
      }
      var delta = pose.toPose2d().minus(seed.toPose2d());
      return delta.getTranslation().getNorm() <= MAX_SEED_OFFSET_METERS
          && Math.abs(delta.getRotation().getRadians()) <= MAX_SEED_YAW_ERROR_RADIANS;
    }

    /** 单标签 PnP 位姿：标签场地位姿经 cameraToTarget 与相机外参反推。 */
    private Pose3d singleTagPose(PhotonTrackedTarget tag) {
      var tagPose = field.getTagPose(tag.getFiducialId()).orElseThrow();
      return tagPose
          .transformBy(tag.getBestCameraToTarget().inverse())
          .transformBy(cameraTransform(camera).inverse());
    }

    private static boolean isFinite(Pose3d pose) {
      var t = pose.getTranslation();
      var r = pose.getRotation();
      return Double.isFinite(t.getX())
          && Double.isFinite(t.getY())
          && Double.isFinite(t.getZ())
          && Double.isFinite(r.getX())
          && Double.isFinite(r.getY())
          && Double.isFinite(r.getZ());
    }

    /** 组装观测：标签合法性（已知且不重复）在此校验，不合法以 tagCount=0 交付。 */
    private FrameObservation frame(
        PhotonPipelineResult result,
        double time,
        Pose3d pose,
        List<PhotonTrackedTarget> targets,
        SolveStrategy strategy,
        double ambiguity,
        boolean independent) {
      return new FrameObservation(
          0,
          result.metadata.sequenceID,
          time,
          result.metadata.publishTimestampNanos / 1e9,
          result.metadata.timeSinceLastPong / 1e9,
          pose.getX(),
          pose.getY(),
          pose.getZ(),
          pose.getRotation().getX(),
          pose.getRotation().getY(),
          pose.getRotation().getZ(),
          countValidTags(targets),
          averageDistance(targets),
          ambiguity,
          independent,
          strategy);
    }

    private int countValidTags(List<PhotonTrackedTarget> targets) {
      var seen = new HashSet<Integer>();
      for (var target : targets) {
        int id = target.getFiducialId();
        if (!fieldTagIds.contains(id) || !seen.add(id)) {
          return 0;
        }
      }
      return targets.size();
    }

    private static double averageDistance(List<PhotonTrackedTarget> targets) {
      return targets.stream()
          .mapToDouble(t -> t.getBestCameraToTarget().getTranslation().getNorm())
          .average()
          .orElse(0);
    }
  }
}
