// 在固定蓝方场地坐标中按联盟镜像目标位姿。
// 命令冻结目标时只转换一次，定位坐标不会随联盟改变。
package frc.robot.field;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** 固定蓝方坐标；冻结命令目标时只变换一次。 */
public final class FieldTransforms {
  private FieldTransforms() {}

  public static Pose2d mirror(Pose2d blue, boolean red, double fieldLength) {
    if (red) {
      return new Pose2d(
          fieldLength - blue.getX(), blue.getY(), Rotation2d.PI.minus(blue.getRotation()));
    }
    return blue;
  }
}
