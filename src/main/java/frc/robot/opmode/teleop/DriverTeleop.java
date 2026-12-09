// 驾驶入口：默认驾驶与按钮绑定在容器构造时安装，根图由基类注册。
// 本类没有需要追加的命令。
package frc.robot.opmode.teleop;

import frc.robot.Robot;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.opmode.Teleop;

/**
 * @Teleop 主操作模式；绑定已在容器就绪，这里只继承根图的注册与取消。
 */
@Teleop(name = "Teleop")
public final class DriverTeleop extends RobotOpMode {
  public DriverTeleop(Robot robot) {
    super(robot);
  }
}
