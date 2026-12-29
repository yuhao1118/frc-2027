// reef 的几何判断：机器人相对 reef 中心在哪一侧、离得够不够远。
// 纯函数：只用传入的位姿、reef 中心和定位是否有效，不读设备。reef 中心由 FieldTransforms 按联盟换边后提供。
package frc.robot.field;

import java.util.Optional;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** reef 的几何判断：reef 近侧、两道距离门和定位有效性。 */
public final class ReefGeometry {
  private static final Pose2d BLUE_CENTER = new Pose2d(4.48945, 4.0259, Rotation2d.ZERO);

  public static ReefContext sense(Pose2d pose, Optional<Alliance> alliance, boolean precise) {
    if (alliance.isEmpty()) {
      return new ReefContext(ReefSide.NEITHER, false, false, precise, false);
    }
    var center = FieldTransforms.forAlliance(BLUE_CENTER, alliance.get() == Alliance.RED);
    return compute(pose, center.getTranslation(), true, precise);
  }

  // 70in / 60in，源 1778 Constants.kt L264–265。
  private static final double SAFE_DISTANCE_FROM_REEF_CENTER = 1.778;
  private static final double SAFE_PLACEMENT_DISTANCE = 1.524;
  private static final double DEADZONE_RAD = Math.toRadians(20.0);

  /** reef 近侧：reef 中心在机器人的右侧还是左侧。 */
  public enum ReefSide {
    RIGHT,
    LEFT,
    NEITHER
  }

  /** 一次 reef 感知的结果：近侧、两道距离门，以及定位和联盟是否有效。 */
  public record ReefContext(
      ReefSide sideCloserToReef,
      boolean atSafeReefDistance,
      boolean atSafePlacementDistance,
      boolean localizationValid,
      boolean allianceKnown) {

    /** 定位不可信或联盟未知时的结果：不猜侧，不放行净空。 */
    public static ReefContext invalid() {
      return new ReefContext(ReefSide.NEITHER, false, false, false, false);
    }
  }

  /**
   * 按蓝方坐标的位姿、reef 中心、定位是否有效，算出 reef 感知结果。
   *
   * <p>位姿不够精确时不猜侧，也不放行净空。两个有效性标志分别保留：日志能区分定位不足和联盟未知。
   */
  public static ReefContext compute(
      Pose2d pose, Translation2d reefCenter, boolean allianceKnown, boolean precise) {
    boolean localizationValid = pose != null && precise;
    if (!localizationValid || !allianceKnown) {
      return new ReefContext(ReefSide.NEITHER, false, false, localizationValid, allianceKnown);
    }
    double dx = reefCenter.getX() - pose.getX();
    double dy = reefCenter.getY() - pose.getY();
    // reef 中心方向与 robot-right 方向的夹角。
    double dirToReef = Math.atan2(dy, dx);
    double robotRight = pose.getRotation().getRadians() - Math.PI / 2;
    double angleToReefCenter = angleBetween(dirToReef, robotRight);

    ReefSide side;
    if (Math.PI / 2 - DEADZONE_RAD < angleToReefCenter
        && angleToReefCenter < Math.PI / 2 + DEADZONE_RAD) {
      side = ReefSide.NEITHER;
    } else if (angleToReefCenter < Math.PI / 2) {
      side = ReefSide.RIGHT;
    } else {
      side = ReefSide.LEFT;
    }

    double distanceToReefCenter = Math.hypot(dx, dy);
    return new ReefContext(
        side,
        distanceToReefCenter > SAFE_DISTANCE_FROM_REEF_CENTER,
        distanceToReefCenter > SAFE_PLACEMENT_DISTANCE,
        true,
        true);
  }

  // 两方向夹角（0..π），用点积公式。
  private static double angleBetween(double first, double second) {
    double cosine = Math.cos(first) * Math.cos(second) + Math.sin(first) * Math.sin(second);
    return Math.acos(Math.clamp(cosine, -1.0, 1.0));
  }

  private ReefGeometry() {}
}
