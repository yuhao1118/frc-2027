// 四个练习项目在 Utility 独立启动。只为旧日志和原场景保留同名 Auto。
// 预览、选择和取消仍走同一套 PracticeAuto 生命周期。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.Utility;

public final class CourseOpModes {
  private CourseOpModes() {}

  @Utility(name = PracticeRoutes.SPRINT, group = "Course")
  @Autonomous(name = PracticeRoutes.SPRINT)
  public static final class Sprint extends PracticeAuto {
    public Sprint(Robot robot) {
      super(robot, PracticeRoutes.SPRINT);
    }
  }

  @Utility(name = PracticeRoutes.SLALOM, group = "Course")
  @Autonomous(name = PracticeRoutes.SLALOM)
  public static final class Slalom extends PracticeAuto {
    public Slalom(Robot robot) {
      super(robot, PracticeRoutes.SLALOM);
    }
  }

  @Utility(name = PracticeRoutes.DOUBLE_EIGHT, group = "Course")
  @Autonomous(name = PracticeRoutes.DOUBLE_EIGHT)
  public static final class DoubleEight extends PracticeAuto {
    public DoubleEight(Robot robot) {
      super(robot, PracticeRoutes.DOUBLE_EIGHT);
    }
  }

  @Utility(name = PracticeRoutes.OBSTACLE, group = "Course")
  @Autonomous(name = PracticeRoutes.OBSTACLE)
  public static final class Obstacle extends PracticeAuto {
    public Obstacle(Robot robot) {
      super(robot, PracticeRoutes.OBSTACLE);
    }
  }
}
