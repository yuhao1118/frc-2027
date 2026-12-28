// 三桩六圈只调度一趟。装配时从 Choreo 取点，按桩位推导过门方向。
// 选中时发布两个参数，启动时读取并固定本次反馈。
// 切出时撤掉自己发布的参数。回放直接读取同一拍记录的输入。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.field.FieldGrid;
import frc.robot.opmode.RobotOpMode;
import frc.robot.pathplanning.input.ChoreoWaypoints;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.RouteGoal.Point;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.opmode.Autonomous;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

@Autonomous(name = PracticeThreePostOpMode.NAME)
public final class PracticeThreePostOpMode extends RobotOpMode {
  public static final String NAME = "practice-three-post";
  private static final String XY = "ThreePost/KpXy";
  private static final String HEADING = "ThreePost/KpHeading";

  @AutoLog
  public static class FeedbackInputs {
    public double kpXy;
    public double kpHeading;
  }

  private final PathfindToPose command;
  private final FeedbackInputsAutoLogged feedback = new FeedbackInputsAutoLogged();
  private TunableDouble xy;
  private TunableDouble heading;

  public PracticeThreePostOpMode(Robot robot) {
    super(robot);
    var pathfinding = container.pathfinding();
    command = new PathfindToPose(pathfinding, container.threePostGoal());
    command.requirePracticeStation();

    if (!Logger.hasReplaySource()) {
      var defaults = pathfinding.planner().config();
      xy = Tunables.addDouble(XY, defaults.kpXy());
      heading = Tunables.addDouble(HEADING, defaults.kpHeading());
    }
  }

  @Override
  public void disabledPeriodic() {
    command.preview();
  }

  @Override
  public void start() {
    super.start();

    // 原生 Tunable 不参与回放。只记录本次出发用的两个数，途中改值留给下次启动。
    if (!Logger.hasReplaySource()) {
      feedback.kpXy = xy.get();
      feedback.kpHeading = heading.get();
    }

    Logger.processInputs("Pathfinding/Feedback", feedback);
    command.setFeedback(feedback.kpXy, feedback.kpHeading);
    Scheduler.getDefault().schedule(command);
  }

  @Override
  public void close() {
    command.clearPreview();

    if (!Logger.hasReplaySource()) {
      Tunables.remove(XY);
      Tunables.remove(HEADING);
    }
  }

  /** 装配时只读一次编辑文件。无软桩的地图也用这份门序，能不能走由实际通行条件决定。 */
  public static RouteGoal loadGoal(FieldGrid grid) {
    var gates = ChoreoWaypoints.load(NAME);

    if (!grid.ready() || grid.definition().posts().isEmpty()) {
      return RouteGoal.through(NAME, gates);
    }

    var directions = tangents(gates, grid.definition().posts());
    return RouteGoal.through(NAME, gates, directions, excludedCells(grid), grid::clearsPosts);
  }

  // 过门时沿最近桩的切线走。前后两门决定正反方向，车头仍按编辑文件独立自转。
  private static List<Rotation2d> tangents(List<Point> gates, List<Translation2d> posts) {
    var result = new ArrayList<Rotation2d>();

    for (int i = 0; i < gates.size(); i++) {
      var gate = gates.get(i).pose().getTranslation();
      var before = gates.get(Math.max(0, i - 1)).pose().getTranslation();
      var after = gates.get(Math.min(gates.size() - 1, i + 1)).pose().getTranslation();
      var tangent = gate.minus(gate.nearest(posts)).rotateBy(Rotation2d.CCW_PI_2);

      if (tangent.dot(after.minus(before)) < 0) {
        tangent = tangent.times(-1);
      }

      result.add(tangent.getAngle().orElse(Rotation2d.ZERO));
    }

    return result;
  }

  // 给搜索器排除格心。两格间的连线仍由 clearsPosts 检查，避免擦桩。
  private static List<Translation2d> excludedCells(FieldGrid grid) {
    var excluded = new ArrayList<Translation2d>();

    for (int row = 1; row < grid.rows() - 1; row++) {
      for (int col = 1; col < grid.columns() - 1; col++) {
        var center = grid.cellCenter(col, row);

        if (grid.isCellFree(col, row) && !grid.clearsPosts(center, center)) {
          excluded.add(center);
        }
      }
    }

    return excluded;
  }
}
