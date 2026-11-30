// 标定自动的速度限制、终点容差和到位超时。
// 数值采用 SI 单位，不保存共享控制器或命令状态。
package frc.robot.commands.auto;

/** SI 单位标定路线限制；不保存共享控制器或可变命令实例。 */
public final class AutoConstants {
  private AutoConstants() {}

  public static final double MAX_VELOCITY_METERS_PER_SECOND = 3;
  public static final double MAX_ACCELERATION_METERS_PER_SECOND_SQUARED = 3;
  public static final double SETTLE_TIMEOUT_SECONDS = 1;
}
