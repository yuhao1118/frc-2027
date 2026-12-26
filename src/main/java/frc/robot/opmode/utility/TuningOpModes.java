// 调参只能从单独的 Utility 启动，每次明确选择一条标准练习路线。
// 预览和调度都交给现有自动工厂，启动资格在本拍输入更新后才核对。
package frc.robot.opmode.utility;

import frc.robot.Robot;
import frc.robot.opmode.RobotOpMode;
import frc.robot.opmode.utility.CourseTuning.Option;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Utility;

public abstract class TuningOpModes extends RobotOpMode {
  private final Option option;

  private TuningOpModes(Robot robot, Option option) {
    super(robot);
    this.option = option;
  }

  @Override
  public final void disabledPeriodic() {
    container.autoFactory().preview(option.route);
  }

  @Override
  public final void start() {
    super.start();
    var command = container.autoFactory().command(option.route).forTrial(container.courseTuning());
    Scheduler.getDefault().schedule(command);
  }

  @Utility(name = CourseTuning.SPRINT, group = "Tuning")
  public static final class Sprint extends TuningOpModes {
    public Sprint(Robot robot) {
      super(robot, Option.SPRINT);
    }
  }

  @Utility(name = CourseTuning.SLALOM, group = "Tuning")
  public static final class Slalom extends TuningOpModes {
    public Slalom(Robot robot) {
      super(robot, Option.SLALOM);
    }
  }

  @Utility(name = CourseTuning.DOUBLE_EIGHT, group = "Tuning")
  public static final class DoubleEight extends TuningOpModes {
    public DoubleEight(Robot robot) {
      super(robot, Option.DOUBLE_EIGHT);
    }
  }
}
