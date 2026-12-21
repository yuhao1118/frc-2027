// 独立的练习构建与桌面回放入口。常规比赛包不编入本类和练习 OpMode。
// 实车练习只提供标准档。回放由原生日志在 Field 和选路装配时恢复。
package frc.robot;

import frc.robot.opmode.auto.CourseProgram;
import org.wpilib.framework.RobotBase;

public final class PracticeMain {
  private PracticeMain() {}

  public static void main(String... args) {
    RobotBase.startRobot(() -> new Robot(null, CourseProgram.standard()));
  }
}
