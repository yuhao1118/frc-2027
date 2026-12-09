// 自动标定路线：跟随 straight 轨迹，过点门控推进。
// 选中即预览，使能后跟随；联盟与初始位姿在 FollowTrajectory.initialize 冻结。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = "straight")
public final class StraightOpMode extends RobotOpMode {
  public StraightOpMode(Robot robot) {
    super(robot);
  }

  @Override
  public void disabledPeriodic() {
    container.autoFactory().preview("straight");
  }

  @Override
  public void start() {
    super.start();
    CommandScheduler.getInstance().schedule(container.autoFactory().command("straight"));
  }
}
