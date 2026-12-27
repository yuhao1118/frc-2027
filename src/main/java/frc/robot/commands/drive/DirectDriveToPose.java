// 直接向已知目标对位，不寻路。保持期间偏离目标会继续修正。
// 起点冻结目标，稳定到位、超时、接管和定位故障分别结束命令。
package frc.robot.commands.drive;

import frc.robot.commands.drive.DriveCommands.Completion;
import frc.robot.commands.drive.DriveCommands.Motion;
import frc.robot.commands.drive.DriveCommands.Options;
import frc.robot.commands.drive.DriveCommands.Result;
import frc.robot.field.FieldGeometry;
import frc.robot.field.FieldTransforms;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Optional;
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
public final class DirectDriveToPose implements Command, Motion<Double, Pose2d> {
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

  // 限加速度后的输出速度，场地坐标。
  private ChassisVelocities velocity;

  private boolean settledOnce;
  private boolean atGoal;
  private Result result = Result.RUNNING;

  public DirectDriveToPose(
      Drive drive,
      PoseState poseState,
      Supplier<Pose2d> target,
      Options options,
      DoubleSupplier clock,
      BooleanSupplier manualOverride) {
    this(drive, poseState, target, options, clock, manualOverride, null, 0);
  }

  public DirectDriveToPose(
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
    freezeTarget();

    while (result == Result.RUNNING || result == Result.SUCCESS) {
      DriveCommands.applyMotion(drive, poseState, this);

      if (isFinished()) {
        return;
      }

      coroutine.yield();
    }
  }

  // 开始时冻结目标，并用实测速度作为限加速度的起点。
  private void freezeTarget() {
    started = clock.getAsDouble();
    stableSince = Double.NaN;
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

  @Override
  public Optional<Double> readInput(Pose2d pose) {
    if (!poseState.precise()) {
      finish(Result.FAULT);
      return Optional.empty();
    }

    if (manualOverride.getAsBoolean()) {
      finish(Result.MANUAL_OVERRIDE);
      return Optional.empty();
    }

    return Optional.of(clock.getAsDouble());
  }

  @Override
  public Optional<Pose2d> resolveTarget(Pose2d pose, Double now) {
    // 切换只发生一次，保留速度斜坡和总超时。先切目标，再计算本周期的误差。
    if (approaching
        && pose.getTranslation().getDistance(target.getTranslation()) <= .10
        && Math.abs(target.getRotation().minus(pose.getRotation()).getRadians())
            <= Math.toRadians(5)) {
      target = finalPose;
      approaching = false;
      stableSince = Double.NaN;
      logTarget();
    }

    return Optional.of(target);
  }

  @Override
  public Optional<ChassisVelocities> solveVelocity(Pose2d pose, Double now, Pose2d goal) {
    double targetVx = Drive.TRANSLATION_KP * (goal.getX() - pose.getX());
    double targetVy = Drive.TRANSLATION_KP * (goal.getY() - pose.getY());
    double headingError = goal.getRotation().minus(pose.getRotation()).getRadians();
    double targetSpeed = Math.hypot(targetVx, targetVy);
    double maxSpeed = Math.min(options.maxSpeed(), drive.driveModel().maxVelocity());

    if (targetSpeed > maxSpeed) {
      targetVx *= maxSpeed / targetSpeed;
      targetVy *= maxSpeed / targetSpeed;
    }

    velocity = DriveCommands.ramp(drive, options, velocity, targetVx, targetVy, headingError);
    return Optional.of(velocity);
  }

  @Override
  public void updateStatus(Pose2d pose, Double now, Pose2d goal) {
    double distance = Math.hypot(goal.getX() - pose.getX(), goal.getY() - pose.getY());
    double headingError = goal.getRotation().minus(pose.getRotation()).getRadians();
    var measured = poseState.getVelocity();
    boolean within =
        !approaching
            && options.withinTolerance(
                distance, headingError, Math.hypot(measured.vx, measured.vy), measured.omega);
    stableSince = DriveCommands.stableSince(within, stableSince, now);
    atGoal = now - stableSince >= options.stableSeconds();

    // 持续对位只限制第一次到位的时间。之后被推离目标会继续纠偏，不会因最初的计时已过而退出。
    if (atGoal) {
      settledOnce = true;
      result = Result.SUCCESS;
    } else if (result == Result.SUCCESS) {
      result = Result.RUNNING;
    }

    if (!settledOnce && now - started >= options.timeout() && !atGoal) {
      finish(Result.TIMEOUT);
    }

    Logger.recordOutput("Assist/PositionErrorMeters", distance);
    Logger.recordOutput("Assist/HeadingErrorRadians", headingError);
    Logger.recordOutput("Assist/AtGoal", atGoal);
    Logger.recordOutput("Assist/Result", result.name());
  }

  private void finish(Result r) {
    result = DriveCommands.stop(drive, r);
    atGoal = false;
    Logger.recordOutput("Assist/AtGoal", false);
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
    if (result == Result.RUNNING || result == Result.SUCCESS) {
      finish(Result.CANCELLED);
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

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "DriveToPose";
  }
}
