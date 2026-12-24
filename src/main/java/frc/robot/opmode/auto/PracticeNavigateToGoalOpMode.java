// 蓝方动态寻路只在桌面注册。禁用时展示目标与就绪条件，使能才按当拍估计规划。
// 上层根图和模式取消沿用原生生命周期，不持有独立调度器。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PathfindToPose.AUTO_NAME)
public final class PracticeNavigateToGoalOpMode extends RobotOpMode {
  private final PathfindToPose command;

  public PracticeNavigateToGoalOpMode(Robot robot) {
    super(robot);
    command = container.autoFactory().pathfind();
  }

  @Override
  public void disabledPeriodic() {
    command.preview();
  }

  @Override
  public void start() {
    super.start();
    Scheduler.getDefault().schedule(command);
  }

  @Override
  public void close() {
    command.clearPreview();
  }
}
