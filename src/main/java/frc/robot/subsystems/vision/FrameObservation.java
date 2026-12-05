// 相机解算观测：保存完整位姿、时间和质量，并检查可用性。
// 固定大小结构体，作为 AdvantageKit 回放边界直接记录，不经 Gson。
// 位姿用固定蓝方坐标，角度为弧度；Solver 把 PhotonVision 原始结果解算成观测。
package frc.robot.subsystems.vision;

import frc.robot.field.FieldGeometry;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import java.util.ArrayList;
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

  /**
   * 求解策略。LOWEST_AMBIGUITY 仅旧日志回放保留，新求解器不再产生；新增可靠完整单标签 SINGLE_TAG_PNP、Constrained 地面约束 CONSTRAINED
   * 与无解 NO_SOLUTION。枚举顺序固定，旧日志按记录值恢复。
   */
  public enum SolveStrategy {
    MULTITAG,
    HEADING_ASSISTED_SINGLE_TAG,
    LOWEST_AMBIGUITY,
    SINGLE_TAG_PNP,
    NO_SOLUTION,
    CONSTRAINED
  }

  // 帧质量阈值：未来容差与单标签歧义沿用 PhotonVision 建议，解算高度按 6328 经验值。
  // 远距离不设硬上限，靠标准差降权；不另加同步年龄、照片年龄或倾斜门槛。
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

      // 2. Constrained 地面约束解：无 MultiTag 时尝试，固定 headingFree=false、
      //    independentHeading=false；种子来自同帧已知单标签 PnP。成功或 empty+可靠 seed
      //    时直接返回；不可用或 empty+高歧义 seed 时回退后续分支。
      var constrained = tryConstrained(result, time);
      if (constrained != null) {
        return constrained;
      }

      // 3. 可靠完整单标签：在所有可见标签里选歧义最低且 ≤ 阈值的合格目标，用其完整 PnP
      //    解反推三维位姿，不代入历史航向。质量判定与实际求解对应同一目标。
      var reliable = pickReliableSingleTag(result);
      if (reliable != null) {
        return singleTagPnpFrame(result, time, reliable);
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

    /**
     * Constrained 地面约束解分支。返回 CONSTRAINED 帧（成功）、SINGLE_TAG_PNP 帧（empty + 可靠 seed）或 null（不可用 / empty
     * + 高歧义 seed）。null 时由 solve 回退可靠 PnP / 航向辅助 / 无解。
     */
    private FrameObservation tryConstrained(PhotonPipelineResult result, double time) {
      // 收集可见已知标签；逐 Tag 必须恰有 4 个有限角点，否则整帧不调用 Constrained。
      var knownTargets = new ArrayList<PhotonTrackedTarget>();
      for (var target : result.getTargets()) {
        if (!fieldTagIds.contains(target.getFiducialId())) {
          continue;
        }
        var corners = target.getDetectedCorners();
        if (corners == null || corners.size() != 4) {
          return null;
        }
        for (var corner : corners) {
          if (!Double.isFinite(corner.x) || !Double.isFinite(corner.y)) {
            return null;
          }
        }
        knownTargets.add(target);
      }
      if (knownTargets.isEmpty()) {
        return null;
      }

      // 取内参；matrix 与 dist 均须可用，否则跳过 Constrained。
      var calibOpt = calibration.get();
      if (calibOpt.isEmpty()) {
        return null;
      }
      var calib = calibOpt.get();

      // 取曝光时刻历史航向；headingFree=false 调用前必须可用，否则库内 headingBuffer 抛异常。
      var exposureHeading = heading.apply(time);
      if (exposureHeading.isEmpty()) {
        return null;
      }

      // 选 seed：先筛有效有限非负歧义且有限 seedPose 候选，再按歧义最低、并列 Tag ID 升序。
      // NaN 比较均 false 会被选为 seed 且阻止后续合法候选替换；Infinity 同理。必须 finite 且 ≥0。
      PhotonTrackedTarget seed = null;
      Pose3d seedPose = null;
      for (var target : knownTargets) {
        double ambiguity = target.getPoseAmbiguity();
        if (!Double.isFinite(ambiguity) || ambiguity < 0) {
          continue;
        }
        Pose3d pose = singleTagPose(target);
        if (!isFinite(pose)) {
          continue;
        }
        if (seed == null
            || ambiguity < seed.getPoseAmbiguity()
            || (ambiguity == seed.getPoseAmbiguity()
                && target.getFiducialId() < seed.getFiducialId())) {
          seed = target;
          seedPose = pose;
        }
      }
      if (seed == null) {
        return null;
      }

      // 注入曝光航向后调用 Constrained；headingFree=false、headingScaleFactor=1.0。
      estimator.resetHeadingData(time, exposureHeading.get());
      var constrained =
          estimator.estimateConstrainedSolvepnpPose(
              result, calib.cameraMatrix(), calib.distCoeffs(), seedPose, false, 1.0);
      if (constrained.isPresent()) {
        return frame(
            result,
            time,
            constrained.get().estimatedPose,
            constrained.get().targetsUsed,
            SolveStrategy.CONSTRAINED,
            seed.getPoseAmbiguity(),
            false);
      }

      // Constrained empty：可靠 seed（歧义 ≤ 阈值）返回单标签 PnP；高歧义 seed 不当合格观测。
      if (seed.getPoseAmbiguity() <= MAX_SINGLE_TAG_AMBIGUITY) {
        return singleTagPnpFrame(result, time, seed);
      }
      return null;
    }

    /** 由单标签完整 PnP 解反推三维位姿，组装 SINGLE_TAG_PNP 帧。 */
    private FrameObservation singleTagPnpFrame(
        PhotonPipelineResult result, double time, PhotonTrackedTarget tag) {
      var pose = singleTagPose(tag);
      return frame(
          result,
          time,
          pose,
          List.of(tag),
          SolveStrategy.SINGLE_TAG_PNP,
          tag.getPoseAmbiguity(),
          true);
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

    /** 选歧义最低且有效的合格单标签；并列按标签 ID 升序。无效歧义（-1）不进入此分支。 */
    private PhotonTrackedTarget pickReliableSingleTag(PhotonPipelineResult result) {
      PhotonTrackedTarget best = null;
      for (var target : result.getTargets()) {
        int id = target.getFiducialId();
        double ambiguity = target.getPoseAmbiguity();
        // 合格：已知场地标签 + 有效歧义（非 -1）+ 歧义 ≤ 阈值。
        if (!fieldTagIds.contains(id) || ambiguity < 0 || ambiguity > MAX_SINGLE_TAG_AMBIGUITY) {
          continue;
        }
        if (best == null
            || ambiguity < best.getPoseAmbiguity()
            || (ambiguity == best.getPoseAmbiguity() && id < best.getFiducialId())) {
          best = target;
        }
      }
      return best;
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
