// 四项固定训练共用预览和调度，起步条件与控制上限由 AutoFactory 和跟随器检查。
// 正式训练使用预热时的默认值，不读取临时试调申请。
package frc.robot.opmode.utility;

import frc.robot.Robot;
import frc.robot.opmode.RobotOpMode;
import frc.robot.opmode.auto.PracticeRoutes;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Utility;

public abstract class CourseOpModes extends RobotOpMode {
  private final String name;

  private CourseOpModes(Robot robot, String name) {
    super(robot);
    this.name = name;
  }

  @Override
  public final void disabledPeriodic() {
    container.autoFactory().preview(name);
  }

  @Override
  public final void start() {
    super.start();
    Scheduler.getDefault().schedule(container.autoFactory().command(name));
  }

  @Utility(name = PracticeRoutes.SPRINT, group = "Course")
  public static final class Sprint extends CourseOpModes {
    public Sprint(Robot robot) {
      super(robot, PracticeRoutes.SPRINT);
    }
  }

  @Utility(name = PracticeRoutes.SLALOM, group = "Course")
  public static final class Slalom extends CourseOpModes {
    public Slalom(Robot robot) {
      super(robot, PracticeRoutes.SLALOM);
    }
  }

  @Utility(name = PracticeRoutes.DOUBLE_EIGHT, group = "Course")
  public static final class DoubleEight extends CourseOpModes {
    public DoubleEight(Robot robot) {
      super(robot, PracticeRoutes.DOUBLE_EIGHT);
    }
  }

  @Utility(name = PracticeRoutes.OBSTACLE, group = "Course")
  public static final class Obstacle extends CourseOpModes {
    public Obstacle(Robot robot) {
      super(robot, PracticeRoutes.OBSTACLE);
    }
  }
}
