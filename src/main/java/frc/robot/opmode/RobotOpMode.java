// OpMode 基类：注入 Robot，提供 start/end 的统一取消语义。
// 子类在 start 安排本模式命令；命令的周期执行由调度器统一驱动。
package frc.robot.opmode;

import frc.robot.Robot;
import frc.robot.RobotContainer;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.OpMode;

/** 注入 Robot 并在 start/end 取消全部命令；子类只安排本模式的命令。 */
public abstract class RobotOpMode implements OpMode {
  protected final RobotContainer container;

  protected RobotOpMode(Robot robot) {
    container = robot.container();
  }

  @Override
  public void start() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void end() {
    CommandScheduler.getInstance().cancelAll();
  }
}
