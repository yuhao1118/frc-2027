// OpMode 基类：start 构造并调度上层根图，end 只取消这张根图。
// 子类在 start 追加本模式特有的命令；命令的周期执行由调度器统一驱动。
package frc.robot.opmode;

import frc.robot.Robot;
import frc.robot.RobotContainer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.OpMode;

/** 注入 Robot 并在 start/end 注册和取消根图；子类只安排本模式的其它命令。 */
public abstract class RobotOpMode implements OpMode {
  protected final RobotContainer container;
  private Command rootGraph;

  protected RobotOpMode(Robot robot) {
    container = robot.container();
  }

  @Override
  public void start() {
    rootGraph = container.superstructure().buildRootGraph();
    Scheduler.getDefault().schedule(rootGraph);
  }

  @Override
  public void end() {
    Scheduler.getDefault().cancel(rootGraph);
  }
}
