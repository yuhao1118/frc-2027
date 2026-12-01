// 自动标定路线：跟随 figure8 轨迹，过点门控推进。
// 选中即预览，使能后跟随；联盟与初始位姿在 FollowTrajectory.initialize 冻结。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = "figure8")
public final class Figure8OpMode extends RobotOpMode {
  public Figure8OpMode(Robot robot) {
    super(robot);
  }

  @Override
  public void disabledPeriodic() {
    container.previewTrajectory("figure8");
  }

  @Override
  public void start() {
    super.start();
    CommandScheduler.getInstance().schedule(container.autoCommand("figure8"));
  }
}
