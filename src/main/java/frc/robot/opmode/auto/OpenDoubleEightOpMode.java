// 连环双 8开放档的驾驶站入口。仅桌面 SIM 与回放加载。
// 只在练习布局的蓝方启动，选中时预览本车的 Choreo 导出。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeRoutes.OPEN_DOUBLE_EIGHT)
public final class OpenDoubleEightOpMode extends PracticeAuto {
  public OpenDoubleEightOpMode(Robot robot) {
    super(robot, PracticeRoutes.OPEN_DOUBLE_EIGHT);
  }
}
