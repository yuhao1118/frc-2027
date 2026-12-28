// 按下时冻结目标轴。驾驶员控制沿轴进退，底盘只校正侧偏和车头。
// 到线允许纵向运动，不能作为最终到位或机构动作的许可。
package frc.robot.commands.drive;

import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class AssistDriveAlongLine implements Command {
  private static final double MAX_LATERAL_MPS = 1.0;

  private final Drive drive;
  private final PoseState poseState;
  private final Supplier<DriveRequest> driver;
  private final Pose2d target;
  private final DoubleSupplier clock;

  public AssistDriveAlongLine(
      Drive drive,
      PoseState pose,
      Supplier<DriveRequest> driver,
      Pose2d target,
      DoubleSupplier clock) {
    this.drive = drive;
    this.poseState = pose;
    this.driver = driver;
    this.target = target;
    this.clock = clock;
  }

  @Override
  public void run(Coroutine cycle) {
    var axis = target.getRotation();
    var velocity =
        poseState.getVelocity().toFieldRelative(poseState.getRotation()).toRobotRelative(axis);
    double deadline = clock.getAsDouble() + DriveCommands.ALIGN_TIMEOUT_SECONDS;
    double stableSince = Double.NaN;
    boolean onLine = false;
    Logger.recordOutput("Assist/Stage", "LATERAL");
    Logger.recordOutput("Assist/TargetPose", target);
    Logger.recordOutput("Assist/AtGoal", false);
    Logger.recordOutput("Assist/Result", "RUNNING");

    while (true) {
      var input = driver.get();

      if (!input.connected() || !poseState.precise()) {
        Logger.recordOutput("Assist/Result", "FAULT");
        return;
      }

      if (DriveCommands.lateralOverride(input, axis)) {
        Logger.recordOutput("Assist/Result", "MANUAL_OVERRIDE");
        return;
      }

      // 在目标坐标系中只看侧偏和车头。沿轴速度由驾驶员决定。
      var pose = poseState.getPose();
      var offset = pose.relativeTo(target);
      double error = -offset.getY();
      double angle = -offset.getRotation().getRadians();
      var measured = poseState.getVelocity().toFieldRelative(offset.getRotation());
      boolean within =
          DriveCommands.withinTolerance(
              Math.abs(error), angle, Math.abs(measured.vy), measured.omega);
      double now = clock.getAsDouble();

      // 已经对齐后再偏出，才给这次纠偏一段完整的时间。
      if (onLine && !within) {
        deadline = now + DriveCommands.ALIGN_TIMEOUT_SECONDS;
      }

      stableSince = DriveCommands.stableSince(within, stableSince, now);
      onLine = now - stableSince >= DriveCommands.STABLE_SECONDS;

      if (!onLine && now >= deadline) {
        Logger.recordOutput("Assist/Result", "TIMEOUT");
        return;
      }

      velocity = calculateVelocity(input, error, angle, velocity);
      drive.runVelocity(velocity.toRobotRelative(offset.getRotation()));
      Logger.recordOutput("Assist/LateralErrorMeters", error);
      Logger.recordOutput("Assist/HeadingErrorRadians", angle);
      Logger.recordOutput("Assist/OnLine", onLine);
      cycle.yield();
    }
  }

  private ChassisVelocities calculateVelocity(
      DriveRequest input, double error, double angle, ChassisVelocities previous) {
    var joystick = DriveCommands.robotRelative(input, drive.driveModel(), target.getRotation());
    double scale = input.slow() ? .25 : 1;
    double limit = Math.min(DriveCommands.MAX_SPEED_MPS, drive.driveModel().maxVelocity()) * scale;
    double forward = Math.clamp(joystick.vx, -limit, limit);

    // 先给纵向留足空间，剩余速度预算才用于自动纠偏。
    double remaining = Math.sqrt(Math.max(0, limit * limit - forward * forward));
    double maxSide = Math.min(remaining, MAX_LATERAL_MPS * scale);
    double side = Math.clamp(Drive.TRANSLATION_KP * error, -maxSide, maxSide);
    return DriveCommands.ramp(drive, previous, forward, side, angle);
  }

  @Override
  public void onExit() {
    drive.stop();
    Logger.recordOutput("Assist/OnLine", false);
  }

  @Override
  public void onCancel() {
    Logger.recordOutput("Assist/Result", "CANCELLED");
  }

  @Override
  public String name() {
    return "DriveLateralAlign";
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }
}
