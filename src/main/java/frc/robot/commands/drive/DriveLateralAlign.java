// 按下时冻结目标轴。驾驶员控制沿轴进退，底盘只校正侧偏和车头。
// 到线允许纵向运动，不能作为最终到位或机构动作的许可。
package frc.robot.commands.drive;

import frc.robot.commands.drive.DriveToPose.Options;
import frc.robot.commands.drive.DriveToPose.Result;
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
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class DriveLateralAlign implements Command {
  private static final double MAX_LATERAL_MPS = 1.0;
  private final Options options = Options.held();
  private final Drive drive;
  private final PoseState pose;
  private final Supplier<DriveRequest> driver;
  private final Pose2d target;
  private final DoubleSupplier clock;
  private ChassisVelocities velocity;
  private double stableSince;
  private double deadline;
  private boolean onLine;
  private Result result;

  public DriveLateralAlign(
      Drive drive,
      PoseState pose,
      Supplier<DriveRequest> driver,
      Pose2d target,
      DoubleSupplier clock) {
    this.drive = drive;
    this.pose = pose;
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
    velocity = inTargetFrame(pose.getVelocity());
    Logger.recordOutput("Assist/Stage", "LATERAL");
    Logger.recordOutput("Assist/TargetPose", target);
    Logger.recordOutput("Assist/AtGoal", false);
    Logger.recordOutput("Assist/Result", result.name());
    while (step()) {
      coroutine.yield();
    }
  }

  private ChassisVelocities inTargetFrame(ChassisVelocities robot) {
    return robot.toFieldRelative(pose.getRotation()).toRobotRelative(target.getRotation());
  }

  // 接管检查保留原始摇杆幅度，不用死区、平方或慢速后的速度判断意图。
  static boolean override(DriveRequest input, Rotation2d heading, Rotation2d axis) {
    Rotation2d reference = input.forwardDirection();
    if (input.robotRelative()) {
      reference = heading;
    }
    double norm = Math.max(1, Math.hypot(input.forward(), input.left()));
    var raw = new ChassisVelocities(input.forward() / norm, input.left() / norm, 0);
    double lateral = raw.toRobotRelative(axis.minus(reference)).vy;
    return Math.abs(input.turn()) > .15 || Math.abs(lateral) > .25;
  }

  private boolean step() {
    var input = driver.get();
    if (!DriveCommands.valid(input) || !pose.precise()) {
      result = Result.FAULT;
      return false;
    }
    if (override(input, pose.getRotation(), target.getRotation())) {
      result = Result.MANUAL_OVERRIDE;
      return false;
    }
    double error = -pose.getPose().relativeTo(target).getY();
    double angle = target.getRotation().minus(pose.getRotation()).getRadians();
    double now = clock.getAsDouble();
    updateLine(now, error, angle);
    if (!onLine && now >= deadline) {
      result = Result.TIMEOUT;
      return false;
    }
    var joystick = DriveCommands.robotRelative(input, drive.driveModel(), pose.getRotation());
    double scale = input.slow() ? .25 : 1;
    double limit = Math.min(options.maxSpeed(), drive.driveModel().maxVelocity()) * scale;
    double forward = Math.clamp(inTargetFrame(joystick).vx, -limit, limit);
    // 先给纵向留足空间，剩余速度预算才用于自动纠偏。
    double remaining = Math.sqrt(Math.max(0, limit * limit - forward * forward));
    double maxSide = Math.min(remaining, MAX_LATERAL_MPS * scale);
    double side = Math.clamp(Drive.TRANSLATION_KP * error, -maxSide, maxSide);
    velocity = DriveCommands.ramp(drive, options, velocity, forward, side, angle);
    drive.runVelocity(
        velocity.toFieldRelative(target.getRotation()).toRobotRelative(pose.getRotation()));
    Logger.recordOutput("Assist/LateralErrorMeters", error);
    Logger.recordOutput("Assist/HeadingErrorRadians", angle);
    Logger.recordOutput("Assist/OnLine", onLine);
    return true;
  }

  private void updateLine(double now, double error, double angle) {
    var measured = inTargetFrame(pose.getVelocity());
    boolean within =
        Math.abs(error) <= options.positionTolerance()
            && Math.abs(angle) <= options.angleTolerance()
            && Math.abs(measured.vy) <= options.speedTolerance()
            && Math.abs(measured.omega) <= options.omegaTolerance();
    if (!within) {
      if (onLine) {
        deadline = now + options.timeout();
      }
      onLine = false;
      stableSince = Double.NaN;
    } else {
      if (Double.isNaN(stableSince)) {
        stableSince = now;
      }
      onLine = now - stableSince >= options.stableSeconds();
    }
  }

  public boolean onLine() {
    return onLine;
  }

  public Result result() {
    return result;
  }

  @Override
  public void onExit() {
    drive.stop();
    onLine = false;
    if (result == Result.RUNNING) {
      result = Result.CANCELLED;
    }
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
