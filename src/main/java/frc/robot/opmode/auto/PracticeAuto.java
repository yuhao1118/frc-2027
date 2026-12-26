// 固定训练工具和历史自动共用原生生命周期。驾驶站选择与启动都查本车同一份登记表。
// 准入检查、联盟、速度上限与预览在 AutoFactory 统一处理。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command3.Scheduler;

abstract class PracticeAuto extends RobotOpMode {
  private final String name;

  PracticeAuto(Robot robot, String name) {
    super(robot);
    this.name = name;
  }

  @Override
  public void disabledPeriodic() {
    container.autoFactory().preview(name);
  }

  @Override
  public void start() {
    super.start();
    Scheduler.getDefault().schedule(container.autoFactory().command(name));
  }
}
