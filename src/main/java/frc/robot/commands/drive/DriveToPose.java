// 使用统一的位姿控制器完成驾驶对位与自动终点收敛。
// 起点冻结目标，稳定到位、超时、接管和定位故障分别结束命令。
package frc.robot.commands.drive;

import frc.robot.commands.auto.AutoConstants;
import frc.robot.subsystems.drive.Drive;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** 一个控制器同时服务自动终点收敛与驾驶对位；目标在命令开始时冻结。 */
public final class DriveToPose extends Command {
  public enum Completion {
    FINISH,
    HOLD
  }

  public enum Result {
    RUNNING,
    SUCCESS,
    TIMEOUT,
    CANCELLED,
    FAULT,
    MANUAL_OVERRIDE
  }

  /** 到位判定与运动限制由场景选择：settle 用于自动收敛，held 用于持续对位。 */
  public record Options(
      Completion completion,
      double timeout,
      double positionTolerance,
      double angleTolerance,
      double speedTolerance,
      double omegaTolerance,
      double stableSeconds,
      double maxSpeed,
      double acceleration,
      double angularAcceleration) {
    public static Options settle() {
      return new Options(
          Completion.FINISH,
          AutoConstants.SETTLE_TIMEOUT_SECONDS,
          .05,
          Math.toRadians(2),
          .1,
          .15,
          .15,
          3,
          3,
          10);
    }

    public static Options held() {
      return new Options(Completion.HOLD, 5, .05, Math.toRadians(2), .1, .15, .15, 2, 3, 10);
    }
  }

  private final Drive drive;
  private final Supplier<Pose2d> targetSupplier;
  private final Options options;
  private final DoubleSupplier clock;
  private final BooleanSupplier manualOverride;

  private Pose2d target;
  private double started;
  private double stableSince;
  private boolean stabilityActive;

  // 限加速度后的输出速度，场地坐标。
  private double vx;
  private double vy;
  private double omega;

  private boolean settledOnce;
  private boolean atGoal;
  private Result result = Result.RUNNING;

  public DriveToPose(
      Drive drive,
      Supplier<Pose2d> target,
      Options options,
      DoubleSupplier clock,
      BooleanSupplier manualOverride) {
    this.drive = drive;
    targetSupplier = target;
    this.options = options;
    this.clock = clock;
    this.manualOverride = manualOverride;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    started = clock.getAsDouble();
    stabilityActive = false;
    settledOnce = false;
    atGoal = false;
    result = Result.RUNNING;
    target = targetSupplier.get();
    if (!drive.localization().precise()) {
      finish(Result.FAULT);
      return;
    }
    var measured = drive.getVelocity().toFieldRelative(drive.getRotation());
    vx = measured.vx;
    vy = measured.vy;
    omega = measured.omega;
    Logger.recordOutput("Assist/TargetPose", target);
  }

  @Override
  public void execute() {
    if (result != Result.RUNNING && result != Result.SUCCESS) {
      return;
    }
    if (!drive.localization().precise()) {
      finish(Result.FAULT);
      return;
    }
    if (manualOverride.getAsBoolean()) {
      finish(Result.MANUAL_OVERRIDE);
      return;
    }

    // 目标与误差在场地坐标计算，输出按当前估计朝向转换。
    double now = clock.getAsDouble();
    var pose = drive.getPose();
    double xError = target.getX() - pose.getX();
    double yError = target.getY() - pose.getY();
    double headingError = target.getRotation().minus(pose.getRotation()).getRadians();
    updateVelocity(xError, yError, headingError);
    drive.runVelocity(new ChassisVelocities(vx, vy, omega).toRobotRelative(pose.getRotation()));
    updateCompletion(now, xError, yError, headingError);
    logErrors(xError, yError, headingError);
  }

  private void updateVelocity(double xError, double yError, double headingError) {
    double targetVx = Drive.TRANSLATION_KP * xError;
    double targetVy = Drive.TRANSLATION_KP * yError;
    double targetSpeed = Math.hypot(targetVx, targetVy);
    double maxSpeed = Math.min(options.maxSpeed(), drive.profile().drive().maxVelocity());
    if (targetSpeed > maxSpeed) {
      targetVx *= maxSpeed / targetSpeed;
      targetVy *= maxSpeed / targetSpeed;
    }

    // 平移按合速度限制加速度，避免两个轴分别限幅改变方向。
    double deltaVx = targetVx - vx;
    double deltaVy = targetVy - vy;
    double deltaSpeed = Math.hypot(deltaVx, deltaVy);
    if (deltaSpeed > 0) {
      double ramp = Math.min(1, options.acceleration() * drive.controlPeriod() / deltaSpeed);
      vx += deltaVx * ramp;
      vy += deltaVy * ramp;
    }

    double desiredOmega =
        Math.clamp(
            DriveConstants.HEADING_KP * headingError,
            -drive.profile().drive().maxOmega(),
            drive.profile().drive().maxOmega());
    omega +=
        Math.clamp(
            desiredOmega - omega,
            -options.angularAcceleration() * drive.controlPeriod(),
            options.angularAcceleration() * drive.controlPeriod());
  }

  /** 稳定到位要求位置、航向与实测速度同时达标并保持约定时长。 */
  private void updateCompletion(double now, double xError, double yError, double headingError) {
    var measured = drive.getVelocity();
    boolean within =
        Math.hypot(xError, yError) <= options.positionTolerance()
            && Math.abs(headingError) <= options.angleTolerance()
            && Math.hypot(measured.vx, measured.vy) <= options.speedTolerance()
            && Math.abs(measured.omega) <= options.omegaTolerance();
    if (!within) {
      stabilityActive = false;
    } else if (!stabilityActive) {
      stableSince = now;
      stabilityActive = true;
    }
    atGoal = stabilityActive && now - stableSince >= options.stableSeconds();
    if (atGoal) {
      settledOnce = true;
      result = Result.SUCCESS;
    } else if (result == Result.SUCCESS) {
      result = Result.RUNNING;
    }
    if (!settledOnce && now - started >= options.timeout() && !atGoal) {
      finish(Result.TIMEOUT);
    }
  }

  private void logErrors(double xError, double yError, double headingError) {
    Logger.recordOutput("Assist/PositionErrorMeters", Math.hypot(xError, yError));
    Logger.recordOutput("Assist/HeadingErrorRadians", headingError);
    Logger.recordOutput("Assist/AtGoal", atGoal);
    Logger.recordOutput("Assist/Result", result.name());
  }

  private void finish(Result r) {
    result = r;
    atGoal = false;
    drive.stop();
    Logger.recordOutput("Assist/Result", r.name());
  }

  @Override
  public boolean isFinished() {
    return result != Result.RUNNING
        && (result != Result.SUCCESS || options.completion() == Completion.FINISH);
  }

  @Override
  public void end(boolean interrupted) {
    if (interrupted) {
      finish(Result.CANCELLED);
    } else {
      drive.stop();
    }
  }

  public Result result() {
    return result;
  }

  public boolean atGoal() {
    return atGoal;
  }

  public Pose2d target() {
    return target;
  }
}
