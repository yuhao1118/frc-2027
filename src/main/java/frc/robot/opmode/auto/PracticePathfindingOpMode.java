// 两个练习 Auto 在停用时预览目标，启动时只调度一次寻路命令。
// 共用练习站限制和预览计时，三桩按需读取启动时的反馈参数。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.opmode.RobotOpMode;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import java.util.Optional;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;

abstract class PracticePathfindingOpMode extends RobotOpMode {
  private final PathfindToPose command;
  protected final Gains defaults;
  protected double readySince = Double.NaN;

  PracticePathfindingOpMode(Robot robot, RouteGoal goal) {
    super(robot);
    defaults = container.pathfinding().planner().config().gains();
    command = new PathfindToPose(container.pathfinding(), goal, this::readFeedback);
    command.requirePracticeStation();
  }

  @Override
  public final void disabledPeriodic() {
    // 即使车已启动，WPILib 创建选项时也会调用这里一次。只有停用时才累计稳定时间。
    if (!command.preview() || !RobotState.isDisabled()) {
      readySince = Double.NaN;
    } else if (Double.isNaN(readySince)) {
      readySince = container.now().getAsDouble();
    }
  }

  @Override
  public final void start() {
    super.start();
    Scheduler.getDefault().schedule(command);
  }

  @Override
  public void close() {
    command.clearPreview();
  }

  protected Optional<Gains> readFeedback() {
    return Optional.of(defaults);
  }
}
