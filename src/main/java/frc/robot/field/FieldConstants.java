// 存放场地尺寸、布局文件路径和公共目标点位，供视觉、命令与 OpMode 共用。
// 点位采用固定蓝方场地坐标，联盟变换由 FieldTransforms 处理；开题前用练习场定义。
package frc.robot.field;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** A/B 共用场地常量；蓝方固定坐标，红方由 FieldTransforms 按场长镜像。 */
public final class FieldConstants {
  private FieldConstants() {}

  // 练习场尺寸；开题后更新为正式场地常量。
  public static final double FIELD_LENGTH_METERS = 16;
  public static final double FIELD_WIDTH_METERS = 8;

  // deploy 相对路径，不含前导斜杠或父目录引用。
  public static final String PRACTICE_FIELD_LAYOUT = "fields/practice.json";

  // 驾驶对位练习点；红方按场长镜像。
  public static final Pose2d ALIGN_PRACTICE_POSE = new Pose2d(3, 3, Rotation2d.ZERO);
}
