// 工具入口：转向动态反向 SysId 辨识。
// start 调度辨识命令，end 取消全部。
package frc.robot.opmode.utility;

import frc.robot.Robot;
import frc.robot.commands.drive.CharacterizeDrive;
import frc.robot.commands.drive.CharacterizeDrive.Options.*;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.Utility;

@Utility(name = "SysIdSteerDynamicReverse")
public final class SteerDynamicReverseOpMode extends RobotOpMode {
  public SteerDynamicReverseOpMode(Robot robot) {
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
                new CharacterizeDrive.Options(Mode.DYNAMIC, Axis.STEER, Direction.REVERSE)));
  }
}
