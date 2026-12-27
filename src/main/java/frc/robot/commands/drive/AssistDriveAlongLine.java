// 按下时冻结目标轴。驾驶员控制沿轴进退，底盘只校正侧偏和车头。
// 到线允许纵向运动，不能作为最终到位或机构动作的许可。
package frc.robot.commands.drive;

import frc.robot.commands.drive.DriveCommands.Motion;
import frc.robot.commands.drive.DriveCommands.Options;
import frc.robot.commands.drive.DriveCommands.Result;
import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class AssistDriveAlongLine implements Command, Motion<DriveRequest, Pose2d> {
  private static final double MAX_LATERAL_MPS = 1.0;

  private final Options options = Options.held();
  private final Drive drive;
  private final PoseState poseState;
  private final Supplier<DriveRequest> driver;
  private final Pose2d target;
  private final DoubleSupplier clock;
  private ChassisVelocities velocity;
  private double stableSince;
  private double deadline;
  private boolean onLine;
  private Result result;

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
  public void run(Coroutine coroutine) {
    result = Result.RUNNING;
    onLine = false;
    stableSince = Double.NaN;
    deadline = clock.getAsDouble() + options.timeout();
    velocity = inTargetFrame(poseState.getVelocity());
    Logger.recordOutput("Assist/Stage", "LATERAL");
    Logger.recordOutput("Assist/TargetPose", target);
    Logger.recordOutput("Assist/AtGoal", false);
    Logger.recordOutput("Assist/Result", result.name());

    while (result == Result.RUNNING) {
      DriveCommands.applyMotion(drive, poseState, this);

      if (result == Result.RUNNING) {
        coroutine.yield();
      }
    }
  }

  private ChassisVelocities inTargetFrame(ChassisVelocities robot) {
    return robot.toFieldRelative(poseState.getRotation()).toRobotRelative(target.getRotation());
  }

  @Override
  public Optional<DriveRequest> readInput(Pose2d pose) {
    var input = driver.get();

    if (!DriveCommands.valid(input) || !poseState.precise()) {
      result = Result.FAULT;
      return Optional.empty();
    }

    if (DriveCommands.lateralOverride(input, target.getRotation())) {
      result = Result.MANUAL_OVERRIDE;
      return Optional.empty();
    }

    return Optional.of(input);
  }

  @Override
  public Optional<Pose2d> resolveTarget(Pose2d pose, DriveRequest input) {
    // 目标轴上的纵向距离由驾驶员控制。只取目标系的横向误差和最短角差。
    var offset = pose.relativeTo(target);
    double angle = target.getRotation().minus(pose.getRotation()).getRadians();
    double now = clock.getAsDouble();

    updateAlignment(now, -offset.getY(), angle);

    if (!onLine && now >= deadline) {
      result = Result.TIMEOUT;
      return Optional.empty();
    }

    return Optional.of(offset);
  }

  @Override
  public Optional<ChassisVelocities> solveVelocity(Pose2d pose, DriveRequest input, Pose2d offset) {
    var joystick = DriveCommands.robotRelative(input, drive.driveModel(), pose.getRotation());
    double scale = input.slow() ? .25 : 1;
    double limit = Math.min(options.maxSpeed(), drive.driveModel().maxVelocity()) * scale;
    double forward = Math.clamp(inTargetFrame(joystick).vx, -limit, limit);

    // 先给纵向留足空间，剩余速度预算才用于自动纠偏。
    double remaining = Math.sqrt(Math.max(0, limit * limit - forward * forward));
    double maxSide = Math.min(remaining, MAX_LATERAL_MPS * scale);
    double side = Math.clamp(Drive.TRANSLATION_KP * -offset.getY(), -maxSide, maxSide);
    double angle = target.getRotation().minus(pose.getRotation()).getRadians();
    velocity = DriveCommands.ramp(drive, options, velocity, forward, side, angle);

    return Optional.of(velocity.toFieldRelative(target.getRotation()));
  }

  @Override
  public void updateStatus(Pose2d pose, DriveRequest input, Pose2d offset) {
    Logger.recordOutput("Assist/LateralErrorMeters", -offset.getY());
    Logger.recordOutput(
        "Assist/HeadingErrorRadians", target.getRotation().minus(pose.getRotation()).getRadians());
    Logger.recordOutput("Assist/OnLine", onLine);
  }

  private void updateAlignment(double now, double error, double angle) {
    var measured = inTargetFrame(poseState.getVelocity());
    boolean within =
        options.withinTolerance(Math.abs(error), angle, Math.abs(measured.vy), measured.omega);

    // 沿线行驶可以持续很久。已经对齐后再偏出时，给这次重新对齐一段完整的超时时间。
    if (!within && onLine) {
      deadline = now + options.timeout();
    }

    stableSince = DriveCommands.stableSince(within, stableSince, now);
    onLine = now - stableSince >= options.stableSeconds();
  }

  public boolean onLine() {
    return onLine;
  }

  public Result result() {
    return result;
  }

  @Override
  public void onExit() {
    if (result == Result.RUNNING) {
      result = Result.CANCELLED;
    }

    result = DriveCommands.stop(drive, result);
    onLine = false;
    Logger.recordOutput("Assist/OnLine", false);
    Logger.recordOutput("Assist/Result", result.name());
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
