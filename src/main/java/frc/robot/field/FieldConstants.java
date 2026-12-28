// 当季任务使用的场地坐标。赛前用训练场的绿色停车框作为单点目标。
// Auto 和手动寻路共用此点，是否可以通过由实际地图决定。
package frc.robot.field;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public final class FieldConstants {
  public static final Pose2d GOAL = new Pose2d(15.2, 4, Rotation2d.ZERO);

  private FieldConstants() {}
}
