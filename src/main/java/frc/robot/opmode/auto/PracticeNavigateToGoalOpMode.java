// 选中时预览当季停车点，启动后从实际位置规划。
// 练习任务仅在蓝方且未接入 FMS 时运行。
package frc.robot.opmode.auto;

import static frc.robot.pathplanning.execution.ExecutionLog.Source.AUTONOMOUS;

import frc.robot.Robot;
import frc.robot.field.FieldConstants;
import frc.robot.opmode.RobotOpMode;
import frc.robot.pathplanning.commands.PathfindToPose;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeNavigateToGoalOpMode.NAME)
public final class PracticeNavigateToGoalOpMode extends RobotOpMode {
  public static final String NAME = "practice-pathfind";

  private final PathfindToPose command;

  public PracticeNavigateToGoalOpMode(Robot robot) {
    super(robot);

    command =
        container
            .navigator()
            .pathfindToPose(FieldConstants.GOAL)
            .logAs(NAME, AUTONOMOUS)
            .onlyWhile(this::canRunPractice);
  }

  private boolean canRunPractice() {
    return container.alliance().orElse(null) == Alliance.BLUE && !RobotState.isFMSAttached();
  }

  @Override
  public void disabledPeriodic() {
    command.log.recordPreview();
  }

  @Override
  public void start() {
    super.start();
    Scheduler.getDefault().schedule(command);
  }

  @Override
  public void close() {
    command.log.clearPreview();
  }
}
