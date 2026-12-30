// 固定放线点与停车框使用本场中心坐标，红蓝方做同一份练习。
// 点对位与沿线驾驶仅在练习场开放，方向都取工位的局部 +X。
package frc.robot.field;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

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

  /** 按训练场图命名，蓝墙在左，上方为 −Y。A、B、C 三桩沿 −X 每隔两米。 */
  public record ThreePostMarks(
      Pose2d aLeft,
      Pose2d aTop,
      Pose2d aRight,
      Pose2d aBottom,
      Pose2d bBottom,
      Pose2d bRight,
      Pose2d bTop,
      Pose2d cTop,
      Pose2d cRight,
      Pose2d cBottom) {}

  public static ThreePostMarks threePostMarks(FieldDefinition field) {
    var a =
        switch (field) {
          case PRACTICE -> new Translation2d(6.259, -.9785);
          case CRESCENDO -> new Translation2d(6.2705, -.8945);
          case REEFSCAPE -> new Translation2d(6.774, -.974);
          case REBUILT -> new Translation2d(6.2705, -.9655);
        };
    double x = a.getX();
    double y = a.getY();
    // 两端目标各向场内收 8 cm，验收仍以原始放线位置为准。
    return new ThreePostMarks(
        new Pose2d(x + .92, y, Rotation2d.fromDegrees(-90)),
        new Pose2d(x, y - 1, Rotation2d.PI),
        new Pose2d(x - 1, y, Rotation2d.fromDegrees(90)),
        new Pose2d(x, y + 1, Rotation2d.ZERO),
        new Pose2d(x - 2, y + 1, Rotation2d.PI),
        new Pose2d(x - 3, y, Rotation2d.fromDegrees(-90)),
        new Pose2d(x - 2, y - 1, Rotation2d.ZERO),
        new Pose2d(x - 4, y - 1, Rotation2d.PI),
        new Pose2d(x - 4.92, y, Rotation2d.fromDegrees(90)),
        new Pose2d(x - 4, y + 1, Rotation2d.ZERO));
  }
}
