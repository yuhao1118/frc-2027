// 连环双 8入口。只在练习包、桌面赛道和回放中参与原生注解扫描。
// 档位在开局锁定，驾驶站选择不能绕过路线限制。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = DoubleEightOpMode.NAME)
public final class DoubleEightOpMode extends CourseOpMode {
  static final String NAME = "course-double-eight";

  public DoubleEightOpMode(Robot robot) {
    super(robot, NAME);
  }
}
