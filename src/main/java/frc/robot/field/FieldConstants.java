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
  public static final class ThreePostMarks {
    public final Pose2d aLeft;
    public final Pose2d aTopLeft;
    public final Pose2d aTop;
    public final Pose2d aTopRight;
    public final Pose2d aRight;
    public final Pose2d aBottomRight;
    public final Pose2d aBottom;
    public final Pose2d aBottomLeft;
    public final Pose2d bBottomLeft;
    public final Pose2d bBottom;
    public final Pose2d bBottomRight;
    public final Pose2d bRight;
    public final Pose2d bTopRight;
    public final Pose2d bTop;
    public final Pose2d bTopLeft;
    public final Pose2d cTopLeft;
    public final Pose2d cTop;
    public final Pose2d cTopRight;
    public final Pose2d cRight;
    public final Pose2d cBottomRight;
    public final Pose2d cBottom;

    public ThreePostMarks(FieldDefinition field) {
      var a =
          switch (field) {
            case PRACTICE -> new Translation2d(6.259, -.9785);
            case CRESCENDO -> new Translation2d(6.2705, -.8945);
            case REEFSCAPE -> new Translation2d(6.774, -.974);
            case REBUILT -> new Translation2d(6.2705, -.9655);
          };
      double aX = a.getX();
      double bX = aX - 2;
      double cX = aX - 4;
      double y = a.getY();
      // 斜向点在半径 1 m 的圆上，车头沿切线。A、C 外侧原标记仍各内收 8 cm。
      double diagonal = Math.sqrt(.5);

      aLeft = new Pose2d(aX + .92, y, Rotation2d.fromDegrees(-90));
      aTopLeft = new Pose2d(aX + diagonal, y - diagonal, Rotation2d.fromDegrees(-135));
      aTop = new Pose2d(aX, y - 1, Rotation2d.PI);
      aTopRight = new Pose2d(aX - diagonal, y - diagonal, Rotation2d.fromDegrees(135));
      aRight = new Pose2d(aX - 1, y, Rotation2d.fromDegrees(90));
      aBottomRight = new Pose2d(aX - diagonal, y + diagonal, Rotation2d.fromDegrees(45));
      aBottom = new Pose2d(aX, y + 1, Rotation2d.ZERO);
      aBottomLeft = new Pose2d(aX + diagonal, y + diagonal, Rotation2d.fromDegrees(-45));

      bBottomLeft = new Pose2d(bX + diagonal, y + diagonal, Rotation2d.fromDegrees(135));
      bBottom = new Pose2d(bX, y + 1, Rotation2d.PI);
      bBottomRight = new Pose2d(bX - diagonal, y + diagonal, Rotation2d.fromDegrees(-135));
      bRight = new Pose2d(bX - 1, y, Rotation2d.fromDegrees(-90));
      bTopRight = new Pose2d(bX - diagonal, y - diagonal, Rotation2d.fromDegrees(-45));
      bTop = new Pose2d(bX, y - 1, Rotation2d.ZERO);
      bTopLeft = new Pose2d(bX + diagonal, y - diagonal, Rotation2d.fromDegrees(45));

      cTopLeft = new Pose2d(cX + diagonal, y - diagonal, Rotation2d.fromDegrees(-135));
      cTop = new Pose2d(cX, y - 1, Rotation2d.PI);
      cTopRight = new Pose2d(cX - diagonal, y - diagonal, Rotation2d.fromDegrees(135));
      cRight = new Pose2d(cX - .92, y, Rotation2d.fromDegrees(90));
      cBottomRight = new Pose2d(cX - diagonal, y + diagonal, Rotation2d.fromDegrees(45));
      cBottom = new Pose2d(cX, y + 1, Rotation2d.ZERO);
    }
  }
}
