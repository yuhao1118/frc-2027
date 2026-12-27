// 地图目标和三桩各跑一趟。预览不发车，人的启动操作才调度命令。
// 三桩在启动时读取两项反馈。切出后释放自己注册的参数。
package frc.robot.opmode.utility.pathfinding;

import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.Robot;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.opmode.RobotOpMode;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import java.util.Optional;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.LogTable.LoggableType;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Utility;
import org.wpilib.tunable.TunableConfig;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.TunableOption;
import org.wpilib.tunable.Tunables;

public abstract class PathfindingOpModes extends RobotOpMode {
  public static final String MAP_GOAL = "practice-pathfind";

  private final PathfindToPose command;
  protected final Gains defaults;
  protected double readySince = Double.NaN;

  private PathfindingOpModes(Robot robot, RouteGoal goal) {
    super(robot);
    defaults = container.pathfinding().planner().config().gains();
    command = new PathfindToPose(container.pathfinding(), goal, this::readFeedback);
  }

  @Override
  public final void disabledPeriodic() {
    // 即使车已启动，WPILib 创建选项时也会调用这里一次。只有停用时才累计稳定时间。
    if (!command.preview() || !RobotState.isDisabled()) {
      readySince = Double.NaN;
    } else if (Double.isNaN(readySince)) {
      readySince = container.now().getAsDouble();
    }
  }

  @Override
  public final void start() {
    super.start();
    Scheduler.getDefault().schedule(command);
  }

  @Override
  public void close() {
    command.clearPreview();
  }

  protected Optional<Gains> readFeedback() {
    return Optional.of(defaults);
  }

  @Utility(name = MAP_GOAL, group = "Pathfinding")
  public static final class MapGoal extends PathfindingOpModes {
    public MapGoal(Robot robot) {
      super(robot, robot.container().mapGoal());
    }
  }

  @Utility(name = ThreePostGoal.NAME, group = "Pathfinding")
  public static final class ThreePost extends PathfindingOpModes {
    private static final String XY = "ThreePost/KpXy";
    private static final String HEADING = "ThreePost/KpHeading";

    private final FeedbackInputs inputs = new FeedbackInputs();
    private TunableDouble xy;
    private TunableDouble heading;

    public ThreePost(Robot robot) {
      super(robot, robot.container().threePostGoal());

      if (Constants.MODE != Mode.REPLAY) {
        xy = publish(XY, defaults.kpXy());
        heading = publish(HEADING, defaults.kpHeading());
      }
    }

    @Override
    protected Optional<Gains> readFeedback() {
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

    @Override
    public void close() {
      super.close();

      if (xy != null) {
        Tunables.remove(XY);
      }

      if (heading != null) {
        Tunables.remove(HEADING);
      }

      xy = null;
      heading = null;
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
}
