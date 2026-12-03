// 在固定蓝方场地坐标中按联盟镜像目标位姿。
// 命令冻结目标时只转换一次，定位坐标不会随联盟改变。
package frc.robot.field;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** 固定蓝方坐标；冻结命令目标时只变换一次。 */
public final class FieldTransforms {
  private FieldTransforms() {}

  public static Pose2d alignmentPose(Field field, boolean red) {
    return mirror(FieldConstants.ALIGN_PRACTICE_POSE, red, field.getFieldLength());
  }

  /** 保留当前红方沿 Y 镜像的路线约定；后续场地变换只在这里调整。 */
  public static Trajectory<SwerveSample> forAlliance(Trajectory<SwerveSample> blue, boolean red) {
    if (red) {
      return blue.mirrorY();
    }
    return blue;
  }

  public static Pose2d mirror(Pose2d blue, boolean red, double fieldLength) {
    if (red) {
      return new Pose2d(
          fieldLength - blue.getX(), blue.getY(), Rotation2d.PI.minus(blue.getRotation()));
    }
    return blue;
  }
}
