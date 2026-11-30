// 解析 botpose_wpiblue 及内嵌原始标签观测，形成统一相机帧。
// 长度、数值与时间合法性集中在解析边界检查。
package frc.robot.subsystems.vision;

import java.util.HashSet;
import java.util.Optional;
import java.util.Set;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** 解析一份 botpose_wpiblue 载荷，含内嵌的原始标签观测。 */
public record LimelightFrame(
    Pose2d pose,
    double timestampSeconds,
    double zMeters,
    double rollDegrees,
    double pitchDegrees,
    int tagCount,
    double averageDistance,
    double maxAmbiguity,
    Set<Integer> tagIds) {
  public static Optional<LimelightFrame> parse(long publicationNs, double[] values) {
    if (publicationNs <= 0 || values.length < 11) {
      return Optional.empty();
    }
    for (double value : values) {
      if (!Double.isFinite(value)) {
        return Optional.empty();
      }
    }
    if (values[7] < 1 || values[7] > 64 || values[7] != Math.rint(values[7])) {
      return Optional.empty();
    }

    // 固定头之后每个标签占七项，载荷形状与标签数量必须一致。
    int count = (int) values[7];
    if (values.length != 11 + 7 * count || values[6] < 0 || values[6] > 300 || values[9] <= 0) {
      return Optional.empty();
    }

    double ambiguity = 0;
    Set<Integer> ids = new HashSet<>();
    for (int i = 0; i < count; i++) {
      int offset = 11 + 7 * i;
      if (values[offset] <= 0
          || values[offset] != Math.rint(values[offset])
          || values[offset + 6] < 0
          || values[offset + 6] > 1) {
        return Optional.empty();
      }
      ids.add((int) values[offset]);
      ambiguity = Math.max(ambiguity, values[offset + 6]);
    }
    if (ids.size() != count) {
      return Optional.empty();
    }

    // 网络发布时间减去相机延迟，得到定位需要的曝光时刻。
    return Optional.of(
        new LimelightFrame(
            new Pose2d(values[0], values[1], Rotation2d.fromDegrees(values[5])),
            publicationNs / 1e9 - values[6] / 1e3,
            values[2],
            values[3],
            values[4],
            count,
            values[9],
            ambiguity,
            Set.copyOf(ids)));
  }

  public String rejection(VisionField field, double now) {
    if (timestampSeconds > now || now - timestampSeconds > 0.4) {
      return "TimestampOutOfRange";
    }
    if (!field.tagIds().containsAll(tagIds)) {
      return "UnknownTag";
    }
    if (Math.abs(zMeters) > 0.3 || Math.abs(rollDegrees) > 20 || Math.abs(pitchDegrees) > 20) {
      return "NonPlanarPose";
    }
    if (pose.getX() < -0.5
        || pose.getY() < -0.5
        || pose.getX() > field.length() + 0.5
        || pose.getY() > field.width() + 0.5) {
      return "OutsideField";
    }
    if (tagCount == 1 && (maxAmbiguity > 0.2 || averageDistance > 4.0)) {
      return "WeakSingleTag";
    }
    if (averageDistance > 6.0) {
      return "TooFar";
    }
    return "";
  }

  public double xyStdDev() {
    return Math.max(0.08, 0.08 * averageDistance * averageDistance / tagCount);
  }

  public double yawStdDev() {
    // 单标签航向太脆弱，不能用来引导陀螺估计。
    if (tagCount == 1) {
      return 1e6;
    }
    return Math.max(0.08, 0.12 * averageDistance * averageDistance / tagCount);
  }
}
