// 使用统一的位姿控制器完成驾驶对位与自动终点到位。
// 起点冻结目标，稳定到位、超时、接管和定位故障分别结束命令。
package frc.robot.commands.drive;

import frc.robot.field.FieldGeometry;
import frc.robot.field.FieldTransforms;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** 一个控制器同时服务自动终点到位与驾驶对位；目标在命令开始时冻结。 */
public final class DriveToPose implements Command {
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

  /** 到位判定与运动限制由场景选择：settle 用于自动到位，held 用于持续对位。 */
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
          TrajectoryConstants.SETTLE_TIMEOUT_SECONDS,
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
  private final PoseState poseState;
  private final Supplier<Pose2d> targetSupplier;
  private final Options options;
  private final DoubleSupplier clock;
  private final BooleanSupplier manualOverride;

  private final Field field;
  private final double approachDistance;
  private Pose2d finalPose;
  private boolean approaching;
  private Pose2d target;
  private double started;
  private double stableSince;
  private boolean stabilityActive;

  // 限加速度后的输出速度，场地坐标。
  private ChassisVelocities velocity;

  private boolean settledOnce;
  private boolean atGoal;
  private Result result = Result.RUNNING;

  public DriveToPose(
      Drive drive,
      PoseState poseState,
      Supplier<Pose2d> target,
      Options options,
      DoubleSupplier clock,
      BooleanSupplier manualOverride) {
    this(drive, poseState, target, options, clock, manualOverride, null, 0);
  }

  public DriveToPose(
      Drive drive,
      PoseState poseState,
      Supplier<Pose2d> target,
      Options options,
      DoubleSupplier clock,
      BooleanSupplier manualOverride,
      Field field,
      double approachDistance) {
    if (!Double.isFinite(approachDistance)
        || approachDistance < 0
        || (approachDistance > 0 && field == null)) {
      throw new IllegalArgumentException("Invalid approach distance or missing field");
    }
    this.field = field;
    this.approachDistance = approachDistance;
    this.drive = drive;
    this.poseState = poseState;
    targetSupplier = target;
    this.options = options;
    this.clock = clock;
    this.manualOverride = manualOverride;
  }

  @Override
  public void run(Coroutine coroutine) {
    start();
    while (result == Result.RUNNING || result == Result.SUCCESS) {
      step();
      if (isFinished()) {
        return;
      }
      coroutine.yield();
    }
  }

  // 开始时冻结目标，并用实测速度作为限加速度的起点。
  private void start() {
    started = clock.getAsDouble();
    stabilityActive = false;
    settledOnce = false;
    atGoal = false;
    result = Result.RUNNING;
    finalPose = targetSupplier.get();
    target = FieldTransforms.firstTarget(poseState.getPose(), finalPose, approachDistance);
    approaching = !target.equals(finalPose);
    Logger.recordOutput("Assist/FinalPose", finalPose);
    logTarget();
    if (!poseState.precise() || !insideField(finalPose) || !insideField(target)) {
      finish(Result.FAULT);
      return;
    }
    velocity = poseState.getVelocity().toFieldRelative(poseState.getRotation());
  }

  private boolean insideField(Pose2d point) {
    return field == null || FieldGeometry.contains(field, point.getX(), point.getY(), 0);
  }

  private void logTarget() {
    String stage = "FINAL";
    if (approaching) {
      stage = "APPROACH";
    }
    Logger.recordOutput("Assist/Stage", stage);
    Logger.recordOutput("Assist/TargetPose", target);
  }

  private void step() {
    if (!poseState.precise()) {
      finish(Result.FAULT);
      return;
    }
    if (manualOverride.getAsBoolean()) {
      finish(Result.MANUAL_OVERRIDE);
      return;
    }

    // 目标与误差在场地坐标计算，输出按当前估计朝向转换。
    double now = clock.getAsDouble();
    var pose = poseState.getPose();
    // 切换只发生一次，保留速度斜坡和总超时。先切目标，再计算本周期的误差。
    if (approaching
        && pose.getTranslation().getDistance(target.getTranslation()) <= .10
        && Math.abs(target.getRotation().minus(pose.getRotation()).getRadians())
            <= Math.toRadians(5)) {
      target = finalPose;
      approaching = false;
      stabilityActive = false;
      logTarget();
    }
    double xError = target.getX() - pose.getX();
    double yError = target.getY() - pose.getY();
    double headingError = target.getRotation().minus(pose.getRotation()).getRadians();
    updateVelocity(xError, yError, headingError);
    drive.runVelocity(velocity.toRobotRelative(pose.getRotation()));
    updateCompletion(now, xError, yError, headingError);
    logErrors(xError, yError, headingError);
  }

  private void updateVelocity(double xError, double yError, double headingError) {
    double targetVx = Drive.TRANSLATION_KP * xError;
    double targetVy = Drive.TRANSLATION_KP * yError;
    double targetSpeed = Math.hypot(targetVx, targetVy);
    double maxSpeed = Math.min(options.maxSpeed(), drive.driveModel().maxVelocity());
    if (targetSpeed > maxSpeed) {
      targetVx *= maxSpeed / targetSpeed;
      targetVy *= maxSpeed / targetSpeed;
    }

    velocity = DriveCommands.ramp(drive, options, velocity, targetVx, targetVy, headingError);
  }

  /** 稳定到位要求位置、航向与实测速度同时达标并保持约定时长。 */
  private void updateCompletion(double now, double xError, double yError, double headingError) {
    var measured = poseState.getVelocity();
    boolean within =
        !approaching
            && Math.hypot(xError, yError) <= options.positionTolerance()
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
    Logger.recordOutput("Assist/AtGoal", false);
    drive.stop();
    Logger.recordOutput("Assist/Result", r.name());
  }

  /** 结束条件：出现终止结果；SUCCESS 只在 FINISH 场景下结束。 */
  private boolean isFinished() {
    return result != Result.RUNNING
        && (result != Result.SUCCESS || options.completion() == Completion.FINISH);
  }

  @Override
  public void onExit() {
    drive.stop();
  }

  // 被取消时记录取消结果；onExit 先于 onCancel 执行，这里最后写入结果。
  @Override
  public void onCancel() {
    finish(Result.CANCELLED);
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

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "DriveToPose";
  }
}
