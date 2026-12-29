// 当季策略使用的蓝方坐标。单点 Auto 和 Back 共用 Goal。
// 沿线与点对位共用目标轴和接近距离。
package frc.robot.field;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public final class FieldConstants {
  public static final Pose2d GOAL = new Pose2d(15.2, 4, Rotation2d.ZERO);
  public static final Pose2d ALIGNMENT_POSE = new Pose2d(3, 3, Rotation2d.ZERO);
  public static final double APPROACH_METERS = .60;

  private FieldConstants() {}
}
