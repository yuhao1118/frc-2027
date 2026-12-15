// 工具入口：轮径标定，累计转数与陀螺转角计算有效轮径。
// 根图由基类注册；本类只追加标定命令。
package frc.robot.opmode.utility;

import frc.robot.Robot;
import frc.robot.commands.drive.WheelRadiusCalibration;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Utility;

@Utility(name = "WheelRadius")
public final class WheelRadiusOpMode extends RobotOpMode {
  public WheelRadiusOpMode(Robot robot) {
    super(robot);
  }

  @Override
  public void start() {
    super.start();
    Scheduler.getDefault()
        .schedule(
            new WheelRadiusCalibration(container.drive(), container.poseState(), container.now()));
  }
}
