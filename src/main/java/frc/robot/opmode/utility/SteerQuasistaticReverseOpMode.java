// 工具入口：转向准静态反向 SysId 辨识。
// start 调度辨识命令，end 取消全部。
package frc.robot.opmode.utility;

import frc.robot.Robot;
import frc.robot.commands.drive.CharacterizeDrive;
import frc.robot.commands.drive.CharacterizeDrive.Options.*;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.Utility;

@Utility(name = "SysIdSteerQuasistaticReverse")
public final class SteerQuasistaticReverseOpMode extends RobotOpMode {
  public SteerQuasistaticReverseOpMode(Robot robot) {
    super(robot);
  }

  @Override
  public void start() {
    super.start();
    CommandScheduler.getInstance()
        .schedule(
            new CharacterizeDrive(
                container.drive(),
                container.now(),
                new CharacterizeDrive.Options(Mode.QUASISTATIC, Axis.STEER, Direction.REVERSE)));
  }
}
