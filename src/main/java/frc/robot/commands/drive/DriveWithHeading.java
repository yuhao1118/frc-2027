// 保留驾驶员平移输入，同时跟随给定的场地朝向。
// 朝向控制读取 Localization，转向接管或定位失效时释放辅助。
package frc.robot.commands.drive;

import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Rotation2d;

/** 驾驶员平移加上持续供给的场地朝向；驾驶员主动转向即接管释放。 */
public final class DriveWithHeading extends Command {
  private final Drive drive;
  private final Supplier<DriveRequest> request;
  private final Supplier<Rotation2d> target;
  private final boolean freeze;
  private Rotation2d frozenHeading;
  private boolean finished;
  private double omega;

  public DriveWithHeading(
      Drive drive, Supplier<DriveRequest> request, Supplier<Rotation2d> target) {
    this(drive, request, target, false);
  }

  public DriveWithHeading(
      Drive drive,
      Supplier<DriveRequest> request,
      Supplier<Rotation2d> target,
      boolean freezeAtStart) {
    this.drive = drive;
    this.request = request;
    this.target = target;
    freeze = freezeAtStart;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    finished = false;
    omega = drive.getVelocity().omega;
    if (freeze) {
      frozenHeading = target.get();
    }
  }

  @Override
  public void execute() {
    var driverRequest = request.get();

    // 转向超过接管阈值即释放；其余退出条件是输入失效或定位失联。
    boolean override = DriverVelocity.valid(driverRequest) && Math.abs(driverRequest.turn()) > .15;
    if (override || !DriverVelocity.valid(driverRequest) || !drive.localization().healthy()) {
      finished = true;
      drive.stop();
      String reason = "InvalidInput";
      if (override) {
        reason = "ManualOverride";
      }
      Logger.recordOutput("HeadingAssist/Result", reason);
      return;
    }

    // 驾驶平移保持原坐标处理，只替换受加速度限制的角速度。
    var velocity =
        DriverVelocity.robotRelative(driverRequest, drive.profile(), drive.getRotation());
    var heading = headingTarget();
    double error = heading.minus(drive.getRotation()).getRadians();
    double desired =
        Math.clamp(
            DriveConstants.HEADING_KP * error,
            -drive.profile().drive().maxOmega(),
            drive.profile().drive().maxOmega());
    double acceleration = DriveConstants.HEADING_ACCELERATION * drive.controlPeriod();
    omega += Math.clamp(desired - omega, -acceleration, acceleration);

    velocity.omega = omega;
    drive.runVelocity(velocity);

    Logger.recordOutput("HeadingAssist/Target", heading);
    Logger.recordOutput("HeadingAssist/ErrorRadians", error);
    Logger.recordOutput("HeadingAssist/Result", "Running");
  }

  @Override
  public boolean isFinished() {
    return finished;
  }

  private Rotation2d headingTarget() {
    if (freeze) {
      return frozenHeading;
    }
    return target.get();
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
  }
}
