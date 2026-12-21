// 变向穿桩入口。只在练习包、桌面赛道和回放中参与原生注解扫描。
// 档位在开局锁定，驾驶站选择不能绕过路线限制。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = SlalomOpMode.NAME)
public final class SlalomOpMode extends CourseOpMode {
  static final String NAME = "course-slalom";

  public SlalomOpMode(Robot robot) {
    super(robot, NAME);
  }
}
