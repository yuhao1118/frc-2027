// 短暂占用底盘并重置驾驶员前方参考。
// 只修改驾驶坐标约定，不重置场地位姿或 IMU 原始读数。
package frc.robot.commands.drive;

import frc.robot.controls.DriverControls;
import frc.robot.subsystems.drive.Drive;
import org.wpilib.command2.InstantCommand;

/** Briefly interrupts driving to change the operator reference; never resets field pose or IMU. */
public final class ResetDriverHeading extends InstantCommand {
  public ResetDriverHeading(Drive drive, DriverControls controls) {
    super(
        () -> {
          drive.stop();
          controls.resetForward(drive.getRotation());
        },
        drive);
  }
}
