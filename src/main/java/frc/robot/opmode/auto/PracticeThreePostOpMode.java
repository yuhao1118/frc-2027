// 蓝方三桩八字练习按实测位置接入。禁用时预览，启动后按编辑路线连续转头并停车。
// 上层根图和模式取消沿用原生生命周期，不持有独立调度器。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeRoutes.THREE_POST)
public final class PracticeThreePostOpMode extends RobotOpMode {
  private final PathfindToPose command;

  public PracticeThreePostOpMode(Robot robot) {
    super(robot);
    command = container.autoFactory().threePost();
  }

  @Override
  public void disabledPeriodic() {
    command.preview();
  }

  @Override
  public void start() {
    super.start();
    Scheduler.getDefault().schedule(command);
  }

  @Override
  public void close() {
    command.clearPreview();
  }
}
