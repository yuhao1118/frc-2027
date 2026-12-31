// 三桩练习沿用本车的运动约束，只指定点列和交接距离。
// 两方共用固定放线。库先寻路到首点，点间直接跟随。斜向点让相邻标记之间的直线绕开桩心。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.commands.drive.FollowPath;
import frc.robot.commands.drive.PathfindThenFollowPath;
import frc.robot.field.FieldConstants.ThreePostMarks;
import frc.robot.opmode.RobotOpMode;
import java.util.ArrayList;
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
    var marks = new ThreePostMarks(container.fieldDefinition());
    // 两次从 A 桩左侧经上方绕到 B 桩右侧，第一次回到 A 桩，第二次接入 C 桩。
    var fromAToB =
        List.of(
            marks.aLeft,
            marks.aTopLeft,
            marks.aTop,
            marks.aTopRight,
            marks.aRight,
            marks.bBottomLeft,
            marks.bBottom,
            marks.bBottomRight,
            marks.bRight);
    var route = new ArrayList<>(fromAToB);
    route.addAll(
        List.of(
            marks.bTopRight,
            marks.bTop,
            marks.bTopLeft,
            marks.aRight,
            marks.aBottomRight,
            marks.aBottom,
            marks.aBottomLeft));
    route.addAll(fromAToB);
    route.addAll(
        List.of(
            marks.cTopLeft,
            marks.cTop,
            marks.cTopRight,
            marks.cRight,
            marks.cBottomRight,
            marks.cBottom));

    command =
        new PathfindThenFollowPath(container.pathPlanner(), route, container.now())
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
