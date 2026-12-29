// 三桩六圈只调度一趟。选中时从 Choreo 取点，按桩位推导过门方向。
// 禁用时预览门序，启动后由同一条命令行驶到末门。
package frc.robot.opmode.auto;

import static frc.robot.pathplanning.execution.ExecutionLog.Source.AUTONOMOUS;

import frc.robot.Robot;
import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldConstants;
import frc.robot.opmode.RobotOpMode;
import frc.robot.pathplanning.commands.PathfindThroughPoses;
import frc.robot.pathplanning.input.ChoreoWaypoints;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.input.NavigationGrid;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeThreePostOpMode.NAME)
public final class PracticeThreePostOpMode extends RobotOpMode {
  public static final String NAME = "practice-three-post";
  // 0.90 m 方车按外接半径预留空间，再多留 5 cm。
  private static final double CLEARANCE_METERS = Math.hypot(.45, .45) + .05;
  private final PathfindThroughPoses command;

  public PracticeThreePostOpMode(Robot robot) {
    super(robot);
    var gates = ChoreoWaypoints.load(NAME);
    boolean practice = container.navigationGrid().matches(FieldAssembly.PRACTICE);

    if (practice) {
      gates = withTangents(gates);
    }

    var route =
        container
            .navigator()
            .pathfindThroughPoses(gates)
            .logAs(NAME, AUTONOMOUS)
            .onlyWhile(this::canRunPractice);

    if (practice) {
      command = route.requireClearance(PracticeThreePostOpMode::clearsPosts);
    } else {
      command = route;
    }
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

  // 软桩在普通地图上可通行，只有本项练习逐段检查桩和场地边线。
  static boolean clearsPosts(Translation2d from, Translation2d to) {
    if (!insidePostArea(from) || !insidePostArea(to)) {
      return false;
    }

    for (var post : FieldConstants.POSTS) {
      double distance = NavigationGrid.distanceToSegment(post, from, to);

      if (distance < CLEARANCE_METERS + FieldConstants.POST_RADIUS_METERS) {
        return false;
      }
    }

    return true;
  }

  private static boolean insidePostArea(Translation2d point) {
    return point.getX() >= FieldConstants.POST_AREA_MIN.getX() + CLEARANCE_METERS
        && point.getY() >= FieldConstants.POST_AREA_MIN.getY() + CLEARANCE_METERS
        && point.getX() <= FieldConstants.POST_AREA_MAX.getX() - CLEARANCE_METERS
        && point.getY() <= FieldConstants.POST_AREA_MAX.getY() - CLEARANCE_METERS;
  }

  // 从桩心到门的半径求切向，相邻门给出前进方向。
  static List<Point> withTangents(List<Point> gates) {
    var result = new ArrayList<Point>();

    for (int i = 0; i < gates.size(); i++) {
      var gate = gates.get(i).pose().getTranslation();
      var before = gates.get(Math.max(0, i - 1)).pose().getTranslation();
      var after = gates.get(Math.min(gates.size() - 1, i + 1)).pose().getTranslation();
      var tangent = gate.minus(gate.nearest(FieldConstants.POSTS)).rotateBy(Rotation2d.CCW_PI_2);

      if (tangent.dot(after.minus(before)) < 0) {
        tangent = tangent.times(-1);
      }

      result.add(gates.get(i).withTangent(tangent.getAngle().orElse(Rotation2d.ZERO)));
    }

    return List.copyOf(result);
  }
}
