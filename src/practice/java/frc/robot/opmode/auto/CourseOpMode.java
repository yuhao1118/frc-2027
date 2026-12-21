// 练习与赛季路线使用相同的原生调度和预览。只按固定名称向启动时的表请求命令。
// 选择其他路线时交给原有未登记路线出口停车，不自动切到别的练习项目。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.opmode.RobotOpMode;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;

abstract class CourseOpMode extends RobotOpMode {
  private final String name;

  CourseOpMode(Robot robot, String name) {
    super(robot);
    this.name = name;
  }

  @Override
  public void disabledPeriodic() {
    if (container.alliance().orElse(null) == Alliance.RED) {
      container.autoFactory().rejectPreview(name);
      return;
    }
    container.autoFactory().preview(name);
  }

  @Override
  public void start() {
    super.start();
    // 北区的路线旋转 180° 会开进南区障碍。沿用跟随器拒绝未知联盟时的停车出口。
    var side = container.alliance();
    boolean red = side.orElse(null) == Alliance.RED;
    Logger.recordOutput("Course/RedRejected", red);
    if (red) side = Optional.empty();
    Scheduler.getDefault().schedule(container.autoFactory().first(name, side));
  }
}
