// 在持有命令期间将四轮置于 X 形锁定姿态。
// 命令占用 Drive，具体轮组输出和设备保护由底盘执行。
package frc.robot.commands.drive;

import frc.robot.subsystems.drive.Drive;
import org.wpilib.command2.Command;

/**
 * Occupies the complete drivetrain until released/cancelled; also serves as the safe default auto.
 */
public final class LockWheels extends Command {
  private final Drive drive;

  public LockWheels(Drive drive) {
    this.drive = drive;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    drive.stop();
  }

  @Override
  public void execute() {
    drive.stopWithX();
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
  }
}
