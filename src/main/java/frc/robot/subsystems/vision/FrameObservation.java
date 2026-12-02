// 相机解算观测：保存完整位姿、时间和质量，并检查可用性。
// 固定大小结构体，作为 AdvantageKit 回放边界直接记录，不经 Gson。
// 位姿用固定蓝方坐标，角度为弧度；Solver 把 PhotonVision 原始结果解算成观测。
package frc.robot.subsystems.vision;

import frc.robot.subsystems.vision.VisionConfig.Camera;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleFunction;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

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
   * 求解策略。LOWEST_AMBIGUITY 仅旧日志回放保留，新求解器不再产生；新增可靠完整单标签 SINGLE_TAG_PNP 与无解
   * NO_SOLUTION。枚举顺序固定，旧日志按记录值恢复。
   */
  public enum SolveStrategy {
    MULTITAG,
    HEADING_ASSISTED_SINGLE_TAG,
    LOWEST_AMBIGUITY,
    SINGLE_TAG_PNP,
    NO_SOLUTION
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

  public FrameObservation {
    if (solve == null) {
      throw new IllegalArgumentException("Incomplete camera frame");
    }
  }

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
  public String rejection(VisionField field, double now) {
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
    if (x < -.5 || y < -.5 || x > field.length() + .5 || y > field.width() + .5) {
      return "OutsideField";
    }
    // 单标签歧义只约束旧 LOWEST_AMBIGUITY 帧；可靠完整单标签已通过阈值，历史航向辅助不因
    // 完整 PnP 歧义高而被通用门槛误拒。多标签不检查单标签歧义。
    if (tagCount == 1
        && solve != SolveStrategy.SINGLE_TAG_PNP
        && solve != SolveStrategy.HEADING_ASSISTED_SINGLE_TAG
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

  /** 把 PhotonVision 原始结果解算成相机观测；真实与仿真共用。 */
  static final class Solver {
    private final Camera camera;
    private final Field field;
    private final PhotonPoseEstimator estimator;
    private final DoubleFunction<Optional<Rotation2d>> heading;
    private final Set<Integer> fieldTagIds;

    Solver(Camera camera, Field field, DoubleFunction<Optional<Rotation2d>> heading) {
      this.camera = camera;
      this.field = field;
      this.heading = heading;
      estimator = new PhotonPoseEstimator(field, cameraTransform(camera));
      fieldTagIds = new HashSet<>();
      for (var tag : field.getTags()) {
        fieldTagIds.add(tag.getID());
      }
    }

    FrameObservation solve(PhotonPipelineResult result) {
      double time = result.getTimestampSeconds();

      // 1. 多标签联合解优先；成功即独立视觉航向。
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

      // 2. 可靠完整单标签：在所有可见标签里选歧义最低且 ≤ 阈值的合格目标，用其完整 PnP
      //    解反推三维位姿，不代入历史航向。质量判定与实际求解对应同一目标。
      var reliable = pickReliableSingleTag(result);
      if (reliable != null) {
        var tagPose = field.getTagPose(reliable.getFiducialId()).orElse(Pose3d.ZERO);
        var pose =
            tagPose
                .transformBy(reliable.getBestCameraToTarget().inverse())
                .transformBy(cameraTransform(camera).inverse());
        return frame(
            result,
            time,
            pose,
            List.of(reliable),
            SolveStrategy.SINGLE_TAG_PNP,
            reliable.getPoseAmbiguity(),
            true);
      }

      // 3. 历史航向辅助：完整单标签不可靠时，用曝光时刻历史航向加最佳目标距离/角度求平移，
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

      // 4. 无解：保留身份与时间，由 rejection 以 NoSolution 拒绝；不产生仅含历史航向的视觉帧。
      return frame(result, time, Pose3d.ZERO, List.of(), SolveStrategy.NO_SOLUTION, -1, false);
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
