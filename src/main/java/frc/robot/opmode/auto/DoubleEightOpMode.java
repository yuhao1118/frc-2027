// 连环双 8标准档的驾驶站入口。实地练习和 SIM 共用同一条轨迹。
// 只在练习布局的蓝方启动，选中时预览本车的 Choreo 导出。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeRoutes.DOUBLE_EIGHT)
public final class DoubleEightOpMode extends PracticeAuto {
  public DoubleEightOpMode(Robot robot) {
    super(robot, PracticeRoutes.DOUBLE_EIGHT);
  }
}
