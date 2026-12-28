// 三桩六圈只调度一趟。装配时从 Choreo 取点，按桩位推导过门方向。
// 选中时发布两个参数，启动时读取并固定本次反馈。
// 切出时撤掉自己发布的参数。回放直接读取同一拍记录的输入。
package frc.robot.opmode.auto;

import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.Robot;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.field.FieldGrid;
import frc.robot.opmode.RobotOpMode;
import frc.robot.pathplanning.input.ChoreoWaypoints;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.RouteGoal.Point;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.LogTable.LoggableType;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.opmode.Autonomous;
import org.wpilib.tunable.TunableConfig;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.TunableOption;
import org.wpilib.tunable.Tunables;

@Autonomous(name = PracticeThreePostOpMode.NAME)
public final class PracticeThreePostOpMode extends RobotOpMode {
  public static final String NAME = "practice-three-post";
  private static final String XY = "ThreePost/KpXy";
  private static final String HEADING = "ThreePost/KpHeading";

  private final PathfindToPose command;
  private final Gains defaults;
  private final FeedbackInputs inputs = new FeedbackInputs();
  private double readySince = Double.NaN;
  private TunableDouble xy;
  private TunableDouble heading;

  public PracticeThreePostOpMode(Robot robot) {
    super(robot);
    var pathfinding = container.pathfinding();
    defaults = pathfinding.planner().config().gains();
    command = new PathfindToPose(pathfinding, container.threePostGoal(), this::readFeedback);
    command.requirePracticeStation();

    if (Constants.MODE != Mode.REPLAY) {
      xy = publish(XY, defaults.kpXy());
      heading = publish(HEADING, defaults.kpHeading());
    }
  }

  @Override
  public void disabledPeriodic() {
    // WPILib 创建选项时也会调用一次。只有停用时才累计预览合格时间。
    if (!command.preview() || !RobotState.isDisabled()) {
      readySince = Double.NaN;
    } else if (Double.isNaN(readySince)) {
      readySince = container.now().getAsDouble();
    }
  }

  @Override
  public void start() {
    super.start();
    Scheduler.getDefault().schedule(command);
  }

  @Override
  public void close() {
    command.clearPreview();

    if (xy != null) {
      Tunables.remove(XY);
    }

    if (heading != null) {
      Tunables.remove(HEADING);
    }

    xy = null;
    heading = null;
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

  private Optional<Gains> readFeedback() {
    if (Constants.MODE != Mode.REPLAY) {
      if (xy != null) {
        inputs.kpXy = xy.get();
      }

      if (heading != null) {
        inputs.kpHeading = heading.get();
      }
    }

    Logger.processInputs("Pathfinding/Feedback", inputs);

    if (!validGain(inputs.kpXy) || !validGain(inputs.kpHeading)) {
      return Optional.empty();
    }

    var gains = new Gains(inputs.kpXy, inputs.kpHeading);

    if (gains.equals(defaults)) {
      return Optional.of(defaults);
    }

    // 改过反馈时，只有停用预览连续合格才采用本次组合。
    double now = container.now().getAsDouble();

    if (now >= readySince + TrajectoryConfig.SETTLE_STABLE_SECONDS) {
      return Optional.of(gains);
    }

    return Optional.empty();
  }

  private static boolean validGain(double value) {
    return Double.isFinite(value) && value > 0;
  }

  private static TunableDouble publish(String key, double base) {
    var channel = TunableDouble.createConfig(base, TunableConfig.of(TunableOption.ROBUST));

    if (!Tunables.publish(key, channel)) {
      return null;
    }

    // 首次发布可能读到上一个客户端留在 /tune 的值。
    channel.set(base);
    return channel;
  }

  private static final class FeedbackInputs implements LoggableInputs {
    double kpXy = Double.NaN;
    double kpHeading = Double.NaN;

    @Override
    public void toLog(LogTable table) {
      table.put("KpXy", kpXy);
      table.put("KpHeading", kpHeading);
    }

    @Override
    public void fromLog(LogTable table) {
      kpXy = read(table, "KpXy");
      kpHeading = read(table, "KpHeading");
    }

    private static double read(LogTable table, String key) {
      var raw = table.get(key);

      if (raw == null || raw.type != LoggableType.Double) {
        throw new IllegalArgumentException("三桩反馈记录缺失或类型不符 " + key);
      }

      return table.get(key, Double.NaN);
    }
  }
}
