// 变向穿桩标准档的驾驶站入口。实地练习和 SIM 共用同一条轨迹。
// 只在练习布局的蓝方启动，选中时预览本车的 Choreo 导出。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeRoutes.SLALOM)
public final class SlalomOpMode extends PracticeAuto {
  public SlalomOpMode(Robot robot) {
    super(robot, PracticeRoutes.SLALOM);
  }
}
