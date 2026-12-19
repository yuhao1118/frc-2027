// 受阻恢复练习，须先确认整段直线及两侧净空。
// 只在这个选项开启一次受限重试，原 straight 和其他段保持原有行为。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = "recovery")
public final class RecoveryOpMode extends RobotOpMode {
  public RecoveryOpMode(Robot robot) {
    super(robot);
  }

  @Override
  public void disabledPeriodic() {
    container.autoFactory().preview("straight");
  }

  @Override
  public void start() {
    super.start();
    var segment = container.autoFactory().first("straight", container.alliance());
    Scheduler.getDefault().schedule(segment.withStallRecovery());
  }
}
