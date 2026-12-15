// 保留驾驶员平移输入，同时跟随给定的场地朝向。
// 朝向控制读取底盘位姿估计，转向接管或位姿估计不可用时释放辅助。
package frc.robot.commands.drive;

import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Rotation2d;

/** 驾驶员平移加上持续供给的场地朝向；驾驶员主动转向即接管释放。 */
public final class DriveWithHeading implements Command {
  private final Drive drive;
  private final PoseState poseState;
  private final Supplier<DriveRequest> request;
  private final Supplier<Rotation2d> target;
  private final boolean freeze;
  private Rotation2d frozenHeading;
  private double omega;

  public DriveWithHeading(
      Drive drive,
      PoseState poseState,
      Supplier<DriveRequest> request,
      Supplier<Rotation2d> target) {
    this(drive, poseState, request, target, false);
  }

  public DriveWithHeading(
      Drive drive,
      PoseState poseState,
      Supplier<DriveRequest> request,
      Supplier<Rotation2d> target,
      boolean freezeAtStart) {
    this.drive = drive;
    this.poseState = poseState;
    this.request = request;
    this.target = target;
    freeze = freezeAtStart;
  }

  @Override
  public void run(Coroutine coroutine) {
    omega = poseState.getVelocity().omega;
    if (freeze) {
      frozenHeading = target.get();
    }
    while (step()) {
      coroutine.yield();
    }
  }

  /** 推进一个周期；返回 false 表示辅助已释放。 */
  private boolean step() {
    var driverRequest = request.get();

    // 转向超过接管阈值即释放；其余退出条件是输入失效或位姿估计不可用。
    boolean override = DriveCommands.valid(driverRequest) && Math.abs(driverRequest.turn()) > .15;
    if (override || !DriveCommands.valid(driverRequest) || !poseState.healthy()) {
      drive.stop();
      String reason = "InvalidInput";
      if (override) {
        reason = "ManualOverride";
      }
      Logger.recordOutput("HeadingAssist/Result", reason);
      return false;
    }

    // 驾驶平移保持原坐标处理，只替换受加速度限制的角速度。
    var velocity =
        DriveCommands.robotRelative(driverRequest, drive.driveModel(), poseState.getRotation());
    var heading = headingTarget();
    double error = heading.minus(poseState.getRotation()).getRadians();
    double desired =
        Math.clamp(
            Drive.HEADING_KP * error,
            -drive.driveModel().maxOmega(),
            drive.driveModel().maxOmega());
    double acceleration = Drive.HEADING_ACCELERATION * drive.controlPeriod();
    omega += Math.clamp(desired - omega, -acceleration, acceleration);

    velocity.omega = omega;
    drive.runVelocity(velocity);

    Logger.recordOutput("HeadingAssist/Target", heading);
    Logger.recordOutput("HeadingAssist/ErrorRadians", error);
    Logger.recordOutput("HeadingAssist/Result", "Running");
    return true;
  }

  private Rotation2d headingTarget() {
    if (freeze) {
      return frozenHeading;
    }
    return target.get();
  }

  @Override
  public void onExit() {
    drive.stop();
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "DriveWithHeading";
  }
}
