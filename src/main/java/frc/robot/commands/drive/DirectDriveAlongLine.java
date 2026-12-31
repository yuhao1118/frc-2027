// 按下时冻结目标轴。驾驶员控制沿轴进退，底盘只校正侧偏和车头。
// 到线允许纵向运动，不能作为最终到位或机构动作的许可。
package frc.robot.commands.drive;

import static frc.robot.Constants.LOOP_PERIOD_SECONDS;

import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Objects;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

public final class DirectDriveAlongLine implements Command {
  private static final double MAX_SPEED_MPS = 2;
  private static final double MAX_SIDE_MPS = 1;
  private static final double MAX_ACCEL_MPS2 = 3;
  private static final double LATERAL_KP = 5;
  private final Drive drive;
  private final PoseState poseState;
  private final Pose2d target;
  private final DoubleSupplier clock;
  private Supplier<DriveRequest> driver;
  private boolean started;
  private double speedLimit = MAX_SPEED_MPS;

  public DirectDriveAlongLine(
      Drive drive, PoseState poseState, Pose2d target, DoubleSupplier clock) {
    this.drive = drive;
    this.poseState = poseState;
    this.target = target;
    this.clock = clock;
  }

  public DirectDriveAlongLine withSpeedLimit(double metersPerSecond) {
    checkConfigurable();
    if (!Double.isFinite(metersPerSecond) || metersPerSecond <= 0) {
      throw new IllegalArgumentException("Speed limit must be finite and positive");
    }
    speedLimit = Math.min(MAX_SPEED_MPS, metersPerSecond);
    return this;
  }

  private void checkConfigurable() {
    if (started) {
      throw new IllegalStateException("DirectDriveAlongLine already started");
    }
  }

  /** 每拍从同一份驾驶请求判断接管和沿轴速度。 */
  public DirectDriveAlongLine withDriverInput(Supplier<DriveRequest> input) {
    checkConfigurable();
    driver = Objects.requireNonNull(input);
    return this;
  }

  @Override
  public void run(Coroutine cycle) {
    started = true;
    double deadline = clock.getAsDouble() + 5;
    double stableSince = Double.NaN;
    boolean onLine = false;
    Logger.recordOutput("Assist/Stage", "LATERAL");
    Logger.recordOutput("Assist/TargetPose", target);
    Logger.recordOutput("Assist/AtGoal", false);

    if (driver == null) {
      Logger.recordOutput("Assist/Result", "FAULT");
      return;
    }

    var axis = target.getRotation();
    var initial = poseState.getVelocity().toFieldRelative(poseState.getRotation());
    var velocity = initial.toRobotRelative(axis);
    Logger.recordOutput("Assist/Result", "RUNNING");

    while (true) {
      var input = driver.get();

      boolean connected = input != null && input.connected();
      if (!connected || RobotState.isEStopped() || !poseState.precise()) {
        Logger.recordOutput("Assist/Result", "FAULT");
        return;
      }

      if (input.lateralOverride(axis)) {
        Logger.recordOutput("Assist/Result", "MANUAL_OVERRIDE");
        return;
      }

      // 在目标坐标系中只看侧偏和车头。沿轴速度由驾驶员决定。
      var pose = poseState.getPose();
      var offset = pose.relativeTo(target);
      double lateralError = -offset.getY();
      double angle = -offset.getRotation().getRadians();
      var measured = poseState.getVelocity().toFieldRelative(offset.getRotation());
      boolean aligned = Math.abs(lateralError) <= .05 && Math.abs(angle) <= Math.toRadians(2);
      boolean steady = Math.abs(measured.vy) <= .10 && Math.abs(measured.omega) <= .15;
      double now = clock.getAsDouble();
      if (!aligned || !steady) {
        // 已经对齐后再偏出，才给这次纠偏一段完整的时间。
        if (onLine) {
          deadline = now + 5;
        }
        stableSince = Double.NaN;
      } else if (Double.isNaN(stableSince)) {
        stableSince = now;
      }
      onLine = now - stableSince >= .15;
      if (!onLine && now >= deadline) {
        Logger.recordOutput("Assist/Result", "TIMEOUT");
        return;
      }

      velocity = alongLine(velocity, input, offset);
      if (!Drive.finite(velocity)) {
        Logger.recordOutput("Assist/Result", "FAULT");
        return;
      }
      drive.runVelocity(velocity.toRobotRelative(offset.getRotation()));
      Logger.recordOutput("Assist/LateralErrorMeters", lateralError);
      Logger.recordOutput("Assist/HeadingErrorRadians", angle);
      Logger.recordOutput("Assist/OnLine", onLine);
      cycle.yield();
    }
  }

  // 先分配纵向速度，剩余的合速度额度才用于纠偏。
  private ChassisVelocities alongLine(
      ChassisVelocities previous, DriveRequest input, Pose2d offset) {
    var limits = drive.limits();
    var joystick = input.velocityIn(limits, target.getRotation());
    double limit = Math.min(speedLimit, limits.maxVelocity()) * input.speedScale();
    double forward = Math.clamp(joystick.vx, -limit, limit);
    double room = Math.sqrt(Math.max(0, limit * limit - forward * forward));
    double sideLimit = Math.min(room, MAX_SIDE_MPS * input.speedScale());
    double side = Math.clamp(-LATERAL_KP * offset.getY(), -sideLimit, sideLimit);
    var last = new Translation2d(previous.vx, previous.vy);
    var requested = new Translation2d(forward, side);
    var xy = MathUtil.slewRateLimit(last, requested, LOOP_PERIOD_SECONDS, MAX_ACCEL_MPS2);
    double omega =
        DriveWithHeading.headingVelocity(
            previous.omega,
            -offset.getRotation().getRadians(),
            limits.maxOmega(),
            LOOP_PERIOD_SECONDS);
    return new ChassisVelocities(xy.getX(), xy.getY(), omega);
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
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "DirectDriveAlongLine";
  }
}
