// 蓝方练习目标使用本场中心坐标。单点 Auto 和 Back 共用停车框。
// 点对位与沿线驾驶仅在练习场开放，方向都取工位的局部 +X。
package frc.robot.field;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public final class FieldConstants {
  public static final Pose2d ALIGNMENT_POSE = new Pose2d(5.259, 1.0215, Rotation2d.PI);
  public static final double APPROACH_METERS = .60;

  private FieldConstants() {}

  public static Pose2d goal(FieldDefinition field) {
    return switch (field) {
      case PRACTICE -> new Pose2d(-6.941, .0215, Rotation2d.PI);
      case CRESCENDO -> new Pose2d(-6.9295, .1055, Rotation2d.PI);
      case REEFSCAPE -> new Pose2d(-6.426, .026, Rotation2d.PI);
      case REBUILT -> new Pose2d(-6.9295, .0345, Rotation2d.PI);
    };
  }
}
