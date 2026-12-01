// 作为底盘默认命令，将驾驶意图转换成机器人坐标速度请求。
// 输入整形由 DriverVelocity 共用，轮速和轮力约束由 Drive 处理。
package frc.robot.commands.drive;

import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.subsystems.drive.Drive;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.driverstation.RobotState;

/** 底盘默认命令：驾驶员意图到机器人坐标速度的转换在这里，不在子系统内。 */
public final class TeleopDrive extends Command {
  private final Drive drive;
  private final Supplier<DriveRequest> requestSupplier;

  public TeleopDrive(Drive drive, Supplier<DriveRequest> requestSupplier) {
    this.drive = drive;
    this.requestSupplier = requestSupplier;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    drive.stop();
  }

  @Override
  public void execute() {
    var request = requestSupplier.get();
    if (!RobotState.isTeleopEnabled() || !DriveCommands.valid(request)) {
      drive.stop();
      return;
    }
    drive.runVelocity(
        DriveCommands.robotRelative(request, drive.driveModel(), drive.getRotation()));
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
  }
}
