// 三桩练习从 Choreo 读取位姿序列，沿用普通多点寻路。
// 禁用时预览门序，启动后由同一条命令行驶到末门。
package frc.robot.opmode.auto;

import static frc.robot.pathplanning.execution.ExecutionLog.Source.AUTONOMOUS;

import frc.robot.Robot;
import frc.robot.opmode.RobotOpMode;
import frc.robot.pathplanning.commands.PathfindThroughPoses;
import frc.robot.pathplanning.input.ChoreoWaypoints;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeThreePostOpMode.NAME)
public final class PracticeThreePostOpMode extends RobotOpMode {
  public static final String NAME = "practice-three-post";
  private final PathfindThroughPoses command;

  public PracticeThreePostOpMode(Robot robot) {
    super(robot);
    var gates = ChoreoWaypoints.load(NAME);
    command =
        container
            .navigator()
            .pathfindThroughPoses(gates)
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
