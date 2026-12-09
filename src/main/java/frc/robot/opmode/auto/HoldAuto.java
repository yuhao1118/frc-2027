// 自动 Hold：锁轮占据底盘资源，作为安全自动占位。
// start 调度锁轮命令占据底盘，end 取消全部。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = "Hold")
public final class HoldAuto extends RobotOpMode {
  public HoldAuto(Robot robot) {
    super(robot);
  }

  @Override
  public void start() {
    super.start();
    CommandScheduler.getInstance().schedule(container.autoFactory().command("Hold"));
  }
}
