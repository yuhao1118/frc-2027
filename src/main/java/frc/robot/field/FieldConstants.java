// 存放场地尺寸、布局来源和公共目标点位，供视觉、命令与 OpMode 共用。
// 点位采用固定蓝方场地坐标，联盟变换由 FieldTransforms 处理；2025 Reefscape welded。
package frc.robot.field;

import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** A/B 共用场地常量；蓝方固定坐标，红方由 FieldTransforms 换边。 */
public final class FieldConstants {
  private FieldConstants() {}

  // 2027 官方场地发布后只在这里更新选择；尺寸和标签位置直接从布局读取。
  public static final Fields LAYOUT = Fields.FRC_2025_REEFSCAPE_WELDED;

  // 2025 Reefscape reef 中心蓝方坐标（176.75in, 158.5in），源 1778 Constants.kt L74。
  public static final Translation2d BLUE_REEF_CENTER = new Translation2d(4.48945, 4.0259);

  // 驾驶对位练习点；红方由 FieldTransforms 换边得到。
  public static final Pose2d ALIGN_PRACTICE_POSE = new Pose2d(3, 3, Rotation2d.ZERO);
}
