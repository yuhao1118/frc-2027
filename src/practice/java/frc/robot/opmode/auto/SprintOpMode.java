// 急停折返入口。只在练习包、桌面赛道和回放中参与原生注解扫描。
// 档位在开局锁定，驾驶站选择不能绕过路线限制。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = SprintOpMode.NAME)
public final class SprintOpMode extends CourseOpMode {
  static final String NAME = "course-sprint";

  public SprintOpMode(Robot robot) {
    super(robot, NAME);
  }
}
