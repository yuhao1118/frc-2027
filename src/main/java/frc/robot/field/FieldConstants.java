// 当季策略使用的蓝方坐标。单点 Auto 和 Back 共用 Goal。
// 沿线与点对位共用目标轴，三桩的软桩和练习区只约束该项练习。
package frc.robot.field;

import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public final class FieldConstants {
  public static final Pose2d GOAL = new Pose2d(15.2, 4, Rotation2d.ZERO);
  public static final Pose2d ALIGNMENT_POSE = new Pose2d(3, 3, Rotation2d.ZERO);
  public static final double APPROACH_METERS = .60;

  public static final List<Translation2d> POSTS =
      List.of(new Translation2d(2, 5), new Translation2d(4, 5), new Translation2d(6, 5));
  public static final double POST_RADIUS_METERS = .12;
  public static final Translation2d POST_AREA_MIN = new Translation2d(.25, 3);
  public static final Translation2d POST_AREA_MAX = new Translation2d(7.75, 7);

  private FieldConstants() {}
}
