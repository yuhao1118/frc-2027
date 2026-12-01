// 驾驶入口：默认驾驶与按钮绑定在容器构造时安装，这里只清理上一模式的命令。
// start 仅清理上一模式残留命令，绑定已在容器就绪。
package frc.robot.opmode.teleop;

import frc.robot.Robot;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.opmode.Teleop;

/**
 * @Teleop 主操作模式；绑定已在容器就绪，start 仅清理上一模式残留命令。
 */
@Teleop(name = "Teleop")
public final class DriverTeleop extends RobotOpMode {
  public DriverTeleop(Robot robot) {
    super(robot);
  }
}
