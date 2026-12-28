// 三桩六圈只调度一趟。选中时从 Choreo 取点，按桩位推导过门方向。
// 选中时发布两个参数，启动时读取并固定本次反馈。
// 切出时撤掉自己发布的参数。回放直接读取同一拍记录的输入。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.commands.drive.PathfindThroughPoses;
import frc.robot.field.FieldGrid;
import frc.robot.opmode.RobotOpMode;
import frc.robot.pathplanning.input.ChoreoWaypoints;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Rotation2d;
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

  private final PathfindThroughPoses command;
  private final FeedbackInputsAutoLogged feedback = new FeedbackInputsAutoLogged();
  private TunableDouble xy;
  private TunableDouble heading;

  public PracticeThreePostOpMode(Robot robot) {
    super(robot);
    var pathfinding = container.pathfinding();
    var grid = container.navigationGrid();
    var gates = ChoreoWaypoints.load(NAME);

    command =
        new PathfindThroughPoses(pathfinding, NAME, withTangents(gates, grid), grid::clearsPosts);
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
