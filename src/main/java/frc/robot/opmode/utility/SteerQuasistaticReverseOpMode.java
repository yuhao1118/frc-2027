// 工具入口：转向准静态反向 SysId 辨识。
// 根图由基类注册；本类只追加辨识命令。
package frc.robot.opmode.utility;

import frc.robot.Robot;
import frc.robot.commands.drive.CharacterizeDrive;
import frc.robot.commands.drive.CharacterizeDrive.Options.*;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Utility;

@Utility(name = "SysIdSteerQuasistaticReverse")
public final class SteerQuasistaticReverseOpMode extends RobotOpMode {
  public SteerQuasistaticReverseOpMode(Robot robot) {
    super(robot);
  }

  @Override
  public void start() {
    super.start();
    Scheduler.getDefault()
        .schedule(
            new CharacterizeDrive(
                container.drive(),
                container.poseState(),
                container.now(),
                new CharacterizeDrive.Options(Mode.QUASISTATIC, Axis.STEER, Direction.REVERSE)));
  }
}
