// 急停折返开放档的驾驶站入口。仅桌面 SIM 与回放加载。
// 只在练习布局的蓝方启动，选中时预览本车的 Choreo 导出。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeRoutes.OPEN_SPRINT)
public final class OpenSprintOpMode extends PracticeAuto {
  public OpenSprintOpMode(Robot robot) {
    super(robot, PracticeRoutes.OPEN_SPRINT);
  }
}
