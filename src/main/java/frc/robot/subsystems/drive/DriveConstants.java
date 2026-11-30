// 保存底盘反馈增益及朝向控制限制的待调试示例值。
// 硬件和物理参数放在 RobotProfile，实车增益需在地毯上验收。
package frc.robot.subsystems.drive;

/** 待地毯调参的控制器示例值；硬件参数归 RobotProfile。 */
public final class DriveConstants {
  private DriveConstants() {}

  /** 场地平移反馈，(m/s)/m；示例默认值，建议调参区间 0.1..10。 */
  public static final double TRANSLATION_KP = 5;

  /** 场地航向反馈，(rad/s)/rad；示例默认值，建议调参区间 0.1..10。 */
  public static final double HEADING_KP = 5;

  /** 航向加速度，rad/s²；保守示例值。 */
  public static final double HEADING_ACCELERATION = 10;
}
