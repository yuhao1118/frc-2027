// 自动 Hold：锁轮占据底盘资源，作为安全自动占位。
// 根图由基类注册；本类只追加锁轮命令。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = "Hold")
public final class HoldAuto extends RobotOpMode {
  public HoldAuto(Robot robot) {
    super(robot);
  }

  @Override
  public void start() {
    super.start();
    Scheduler.getDefault().schedule(container.autoFactory().command("Hold"));
  }
}
