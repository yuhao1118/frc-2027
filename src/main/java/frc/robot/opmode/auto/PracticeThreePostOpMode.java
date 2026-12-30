// 三桩练习只选必经位姿和本次练习的速度与交接距离。
// 两方共用固定放线。库先寻路到首点，点间直接跟随。斜向点让相邻标记之间的直线绕开桩心。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.commands.drive.FollowPath;
import frc.robot.commands.drive.PathfindThenFollowPath;
import frc.robot.field.FieldConstants;
import frc.robot.opmode.RobotOpMode;
import java.util.List;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeThreePostOpMode.NAME)
public final class PracticeThreePostOpMode extends RobotOpMode {
  public static final String NAME = "practice-three-post";
  private final FollowPath command;

  public PracticeThreePostOpMode(Robot robot) {
    super(robot);
    var p = FieldConstants.threePostMarks(container.fieldDefinition());
    var route =
        List.of(
            p.aLeft(),
            p.aTopLeft(),
            p.aTop(),
            p.aTopRight(),
            p.aRight(),
            p.bBottomLeft(),
            p.bBottom(),
            p.bBottomRight(),
            p.bRight(),
            p.bTopRight(),
            p.bTop(),
            p.bTopLeft(),
            p.aRight(),
            p.aBottomRight(),
            p.aBottom(),
            p.aBottomLeft(),
            p.aLeft(),
            p.aTopLeft(),
            p.aTop(),
            p.aTopRight(),
            p.aRight(),
            p.bBottomLeft(),
            p.bBottom(),
            p.bBottomRight(),
            p.bRight(),
            p.cTopLeft(),
            p.cTop(),
            p.cTopRight(),
            p.cRight(),
            p.cBottomRight(),
            p.cBottom());

    var paths = container.pathPlanner();
    var constraints = paths.pathConstraints(1.30);
    command =
        new PathfindThenFollowPath(paths, route, container.now())
            .withPathConstraints(constraints)
            .withHandoffDistance(.20)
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
