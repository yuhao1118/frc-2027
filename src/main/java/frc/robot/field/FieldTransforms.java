// 按场地对称方式将蓝方策略点换到本方，始终使用中心坐标。
// 入口只换边一次，接近距离沿目标轴计算，定位和标签不换边。
package frc.robot.field;

import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;

public final class FieldTransforms {
  private FieldTransforms() {}

  /** 在已换边的目标局部坐标中后退。越过接近点所在截面后不倒回去。 */
  public static Pose2d firstTarget(Pose2d current, Pose2d goal, double distance) {
    if (distance <= 0 || current.relativeTo(goal).getX() >= -distance) {
      return goal;
    }

    return goal.transformBy(new Transform2d(-distance, 0, Rotation2d.ZERO));
  }

  public static Pose2d forAlliance(Pose2d blue, FieldDefinition field, Alliance alliance) {
    if (alliance == Alliance.BLUE) {
      return blue;
    }
    if (field == FieldDefinition.CRESCENDO) {
      return new Pose2d(-blue.getX(), blue.getY(), Rotation2d.PI.minus(blue.getRotation()));
    }
    return blue.rotateBy(Rotation2d.PI);
  }
}
