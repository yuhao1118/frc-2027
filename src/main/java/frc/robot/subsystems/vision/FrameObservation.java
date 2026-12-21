// 相机解算观测：保存完整位姿、时间和质量，并检查可用性。
// 固定大小结构体，作为 AdvantageKit 回放边界直接记录，不经 Gson。
// 位姿用固定蓝方坐标，角度为弧度。
package frc.robot.subsystems.vision;

import frc.robot.field.FieldGeometry;
import frc.robot.subsystems.vision.VisionObservation.HeadingSource;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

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
  // 普通融合按距离降权，优质单标签的额外门槛在 PhotonFrameSolver 内检查。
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
    return new VisionObservation(
        pose(), captureTime, xyStdDev(), yawStdDev(), headingSource(), source);
  }

  private HeadingSource headingSource() {
    if (!independentHeading) {
      return HeadingSource.ASSISTED;
    }
    if (solve == SolveStrategy.MULTITAG && tagCount >= 2) {
      return HeadingSource.MULTI_TAG;
    }
    if (tagCount == 1
        && (solve == SolveStrategy.FREE_HEADING_SINGLE_TAG
            || solve == SolveStrategy.QUALIFIED_SINGLE_TAG_PNP)) {
      return HeadingSource.QUALIFIED_SINGLE_TAG;
    }
    return HeadingSource.SINGLE_TAG;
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
    // 普通 PnP 已检查过歧义，借历史航向求平移也不依赖完整 PnP 的可信度。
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
}
