// 练习与赛季路线使用相同的原生调度和预览。只按固定名称向启动时的表请求命令。
// 选择其他路线时交给原有未登记路线出口停车，不自动切到别的练习项目。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command3.Scheduler;

abstract class CourseOpMode extends RobotOpMode {
  private final String name;

  CourseOpMode(Robot robot, String name) {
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
