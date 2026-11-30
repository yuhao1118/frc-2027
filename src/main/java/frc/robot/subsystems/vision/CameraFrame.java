// 保存完整相机解算帧，并在输入边界检查质量与时间信息。
// 位姿采用固定蓝方坐标，角度为弧度，帧字段可完整记录回放。
package frc.robot.subsystems.vision;

import com.google.gson.Gson;
import java.util.HashSet;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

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
      // Gson record 适配器会把构造器拒绝包装为 RuntimeException；捕获仅覆盖解析调用。
      throw new IllegalArgumentException("Invalid camera frame", e);
    }
    if (frame == null) {
      throw new IllegalArgumentException("Missing camera frame");
    }
    return frame;
  }

  public String rejection(VisionField field, double now) {
    for (double value :
        new double[] {
          captureTime, publishTime, timeSyncAge, x, y, z, roll, pitch, yaw, distance, ambiguity
        }) {
      if (!Double.isFinite(value)) {
        return "NonFinite";
      }
    }

    // 先检查曝光、交付及同步时间，再检查标签与位姿质量。
    if (captureTime > now + VisionConstants.FUTURE_TOLERANCE_SECONDS
        || now - captureTime > VisionConstants.MAX_CAPTURE_AGE_SECONDS
        || publishTime < captureTime
        || publishTime > now + VisionConstants.FUTURE_TOLERANCE_SECONDS) {
      return "TimestampOutOfRange";
    }
    if (timeSyncAge < 0 || timeSyncAge > VisionConstants.MAX_TIME_SYNC_AGE_SECONDS) {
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
    if (distance <= 0 || distance > VisionConstants.MAX_TAG_DISTANCE_METERS) {
      return "TooFar";
    }
    if (ambiguity < 0 || ambiguity > 1) {
      return "InvalidAmbiguity";
    }
    if (tagIds.length == 1
        && (ambiguity > VisionConstants.MAX_SINGLE_TAG_AMBIGUITY
            || distance > VisionConstants.MAX_SINGLE_TAG_DISTANCE_METERS)) {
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

  public static CameraFrame limelight(String name, long ns, LimelightFrame f) {
    return new CameraFrame(
        name,
        ns,
        f.timestampSeconds(),
        ns / 1e9,
        0,
        f.pose().getX(),
        f.pose().getY(),
        f.zMeters(),
        Math.toRadians(f.rollDegrees()),
        Math.toRadians(f.pitchDegrees()),
        f.pose().getRotation().getRadians(),
        f.tagIds().stream().mapToInt(Integer::intValue).sorted().toArray(),
        f.averageDistance(),
        f.maxAmbiguity(),
        f.tagCount() > 1,
        "MegaTag1");
  }
}
