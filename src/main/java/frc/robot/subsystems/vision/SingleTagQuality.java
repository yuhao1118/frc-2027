// 两家相机使用同一套单标签质量标准。这里只判断一张照片能否参与首次确认。
// 各适配器先核对目标数量、ID 和镜头前向。多帧是否一致由底盘判断。
package frc.robot.subsystems.vision;

import frc.robot.field.FieldGeometry;
import frc.robot.lib.vision.AprilTagGeometry;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;

public final class SingleTagQuality {
  // 训练初值。面积使用占整幅图像的百分比。
  private static final double MAX_AMBIGUITY = .20;
  private static final double MAX_QUALIFIED_AMBIGUITY = .10;
  private static final double MIN_AREA_PERCENT = .20;
  private static final double MAX_DISTANCE_METERS = 2.5;
  private static final double MAX_HEIGHT_METERS = .20;
  private static final double MAX_TILT_RADIANS = Math.toRadians(15);

  private SingleTagQuality() {}

  /** 普通独立解可以修正位置和朝向。 */
  public static boolean reliableAmbiguity(double ambiguity) {
    return ambiguity >= 0 && ambiguity <= MAX_AMBIGUITY;
  }

  /** 同一帧还需看清标签、距离够近、车身姿态合理，才可以累计确认。 */
  public static boolean qualifies(
      Field field,
      Pose3d pose,
      double ambiguity,
      double areaPercent,
      double distanceMeters,
      double[][] corners) {
    boolean unambiguous = ambiguity >= 0 && ambiguity <= MAX_QUALIFIED_AMBIGUITY;
    boolean visible = areaPercent >= MIN_AREA_PERCENT && areaPercent <= 100;
    boolean inRange = distanceMeters > 0 && distanceMeters <= MAX_DISTANCE_METERS;
    return unambiguous
        && visible
        && inRange
        && nearGroundOnField(field, pose)
        && AprilTagGeometry.formsQuadrilateral(corners);
  }

  public static boolean nearGroundOnField(Field field, Pose3d pose) {
    return FieldGeometry.contains(field, pose.getX(), pose.getY(), 0)
        && Math.abs(pose.getZ()) <= MAX_HEIGHT_METERS
        && Math.abs(pose.getRotation().getX()) <= MAX_TILT_RADIANS
        && Math.abs(pose.getRotation().getY()) <= MAX_TILT_RADIANS;
  }
}
