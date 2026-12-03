// 存放场地尺寸、布局来源和公共目标点位，供视觉、命令与 OpMode 共用。
// 点位采用固定蓝方场地坐标，联盟变换由 FieldTransforms 处理；2027 官方场地发布前用 2026 Rebuilt。
package frc.robot.field;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** A/B 共用场地常量；蓝方固定坐标，红方由 FieldTransforms 按场长镜像。 */
public final class FieldConstants {
  private FieldConstants() {}

  // 2026 Rebuilt welded 场地尺寸（WPILib Fields.FRC_2026_REBUILT_WELDED）；2027 官方场地发布后更新。
  public static final double FIELD_LENGTH_METERS = 16.541;
  public static final double FIELD_WIDTH_METERS = 8.069;

  // 驾驶对位练习点；红方按场长镜像。
  public static final Pose2d ALIGN_PRACTICE_POSE = new Pose2d(3, 3, Rotation2d.ZERO);
}
