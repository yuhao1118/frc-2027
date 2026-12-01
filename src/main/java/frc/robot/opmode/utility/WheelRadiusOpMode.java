// 工具入口：轮径标定，累计转数与陀螺转角计算有效轮径。
// start 调度标定命令，end 取消全部。
package frc.robot.opmode.utility;

import frc.robot.Robot;
import frc.robot.commands.drive.WheelRadiusCalibration;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.Utility;

@Utility(name = "WheelRadius")
public final class WheelRadiusOpMode extends RobotOpMode {
  public WheelRadiusOpMode(Robot robot) {
    super(robot);
  }

  @Override
  public void start() {
    super.start();
    CommandScheduler.getInstance()
        .schedule(new WheelRadiusCalibration(container.drive(), container.now()));
  }
}
