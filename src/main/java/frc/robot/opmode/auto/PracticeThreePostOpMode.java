// 三桩练习只选必经位姿和本次练习的速度、交接与方向要求。
// 两个联盟共用固定放线，沿途的绕障拐点由 PathPlanner 根据地图生成。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.commands.drive.PathfindThroughPoses;
import frc.robot.field.FieldConstants;
import frc.robot.opmode.RobotOpMode;
import java.util.List;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeThreePostOpMode.NAME)
public final class PracticeThreePostOpMode extends RobotOpMode {
  public static final String NAME = "practice-three-post";
  private final PathfindThroughPoses command;

  public PracticeThreePostOpMode(Robot robot) {
    super(robot);
    var p = FieldConstants.threePostMarks(container.fieldDefinition());
    var route =
        List.of(
            p.aLeft(),
            p.aTop(),
            p.aRight(),
            p.bBottom(),
            p.bRight(),
            p.bTop(),
            p.aRight(),
            p.aBottom(),
            p.aLeft(),
            p.aTop(),
            p.aRight(),
            p.bBottom(),
            p.bRight(),
            p.cTop(),
            p.cRight(),
            p.cBottom());

    var paths = container.pathPlanner();
    var constraints = paths.pathConstraints(1.30);
    command =
        new PathfindThroughPoses(paths, route, container.now())
            .withPathConstraints(constraints)
            .withHandoffDistance(.20)
            .requireForwardMotion()
            .logAs(NAME)
            .onlyWhile(() -> container.alliance().isPresent() && !RobotState.isFMSAttached());
  }

  @Override
  public void disabledPeriodic() {
    command.recordPreview();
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
