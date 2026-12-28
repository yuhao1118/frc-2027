// 三桩六圈只调度一趟。选中时从 Choreo 取点，按桩位推导过门方向。
// 禁用时预览门序，启动后由同一条命令行驶到末门。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.commands.drive.PathfindThroughPoses;
import frc.robot.field.FieldGrid;
import frc.robot.opmode.RobotOpMode;
import frc.robot.pathplanning.input.ChoreoWaypoints;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeThreePostOpMode.NAME)
public final class PracticeThreePostOpMode extends RobotOpMode {
  public static final String NAME = "practice-three-post";
  private final PathfindThroughPoses command;

  public PracticeThreePostOpMode(Robot robot) {
    super(robot);
    var grid = container.navigationGrid();
    var gates = ChoreoWaypoints.load(NAME);
    var waypoints = withTangents(gates, grid);
    BooleanSupplier canRunPractice =
        () -> container.alliance().orElse(null) == Alliance.BLUE && !RobotState.isFMSAttached();

    command =
        new PathfindThroughPoses(
            container.drive(),
            container.poseState(),
            container.now(),
            container.planner(),
            NAME,
            "AUTONOMOUS",
            waypoints,
            grid::clearsPosts,
            canRunPractice);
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

  // 从桩心到门的半径求切向，相邻门给出前进方向。没有摆桩的场地沿用普通门序。
  static List<Point> withTangents(List<Point> gates, FieldGrid grid) {
    if (!grid.ready() || grid.definition().posts().isEmpty()) {
      return gates;
    }

    var posts = grid.definition().posts();
    var result = new ArrayList<Point>();

    for (int i = 0; i < gates.size(); i++) {
      var gate = gates.get(i).pose().getTranslation();
      var before = gates.get(Math.max(0, i - 1)).pose().getTranslation();
      var after = gates.get(Math.min(gates.size() - 1, i + 1)).pose().getTranslation();
      var tangent = gate.minus(gate.nearest(posts)).rotateBy(Rotation2d.CCW_PI_2);

      if (tangent.dot(after.minus(before)) < 0) {
        tangent = tangent.times(-1);
      }

      result.add(gates.get(i).withTangent(tangent.getAngle().orElse(Rotation2d.ZERO)));
    }

    return List.copyOf(result);
  }
}
