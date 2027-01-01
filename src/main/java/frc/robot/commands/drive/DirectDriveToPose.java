// 固定目标可先走接近点，动态目标直接跟踪最新位姿。到位后默认保持，可配置到位退出。
// 只限制首次到位的时间。按住期间被推离目标仍会继续纠偏。
package frc.robot.commands.drive;

import static frc.robot.Constants.LOOP_PERIOD_SECONDS;

import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.path.Waypoint;
import frc.robot.field.FieldGeometry;
import frc.robot.field.FieldTransforms;
import frc.robot.pathplanning.PathPlannerBridge;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Predicate;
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

public final class DirectDriveToPose implements Command {
  private static final double MAX_SPEED_MPS = 2;
  private static final double MAX_ACCEL_MPS2 = 3;
  private static final double MAX_ANGULAR_ACCEL = 10;
  private static final EndTolerance TOLERANCE = new EndTolerance(.01, Math.toRadians(1.5));
  private final Drive drive;
  private final PoseState poseState;
  private final Supplier<Optional<Pose2d>> targetSupplier;
  private boolean tracking;
  private Optional<Predicate<Pose2d>> finishAtGoal = Optional.empty();
  private Optional<Pose2d> reachedPose = Optional.empty();
  private final DoubleSupplier clock;
  private final PathPlannerBridge paths;
  private BooleanSupplier manualOverride = () -> false;
  private double approachDistance;
  private boolean started;
  private PathConstraints constraints;
  private boolean atGoal;
  private PathFollower follower;

  public DirectDriveToPose(PathPlannerBridge paths, Pose2d target, DoubleSupplier clock) {
    this(paths, fixed(target), clock);
  }

  private static Supplier<Optional<Pose2d>> fixed(Pose2d pose) {
    var goal = Optional.of(pose);
    return () -> goal;
  }

  /** 动态目标每拍取一次，失去目标立即停车。 */
  public static DirectDriveToPose track(
      PathPlannerBridge paths, Supplier<Optional<Pose2d>> target, DoubleSupplier clock) {
    var command = new DirectDriveToPose(paths, target, clock);
    command.tracking = true;
    return command;
  }

  private DirectDriveToPose(
      PathPlannerBridge paths, Supplier<Optional<Pose2d>> target, DoubleSupplier clock) {
    this.paths = paths;
    drive = paths.drive();
    poseState = paths.poseState();
    var limits = drive.limits();
    constraints =
        new PathConstraints(
            Math.min(MAX_SPEED_MPS, limits.maxVelocity()), limits.maxOmega(), MAX_ANGULAR_ACCEL);
    targetSupplier = Objects.requireNonNull(target);
    this.clock = clock;
  }

  /** 原到位判据成立后，业务许可通过才成功退出。未配置时保持对位。 */
  public DirectDriveToPose withFinishAtGoal(Predicate<Pose2d> allowed) {
    checkConfigurable();
    finishAtGoal = Optional.of(allowed);
    return this;
  }

  public DirectDriveToPose withApproachMeters(double meters) {
    checkConfigurable();
    if (tracking) {
      throw new IllegalStateException("Moving targets have no fixed approach point");
    }
    if (!Double.isFinite(meters) || meters <= 0) {
      throw new IllegalArgumentException("Approach distance must be finite and positive");
    }
    approachDistance = meters;
    return this;
  }

  public DirectDriveToPose withManualOverride(BooleanSupplier override) {
    checkConfigurable();
    manualOverride = Objects.requireNonNull(override);
    return this;
  }

  public DirectDriveToPose withPathConstraints(PathConstraints requested) {
    checkConfigurable();
    constraints = constraints.min(requested);
    return this;
  }

  private void checkConfigurable() {
    if (started) {
      throw new IllegalStateException("DirectDriveToPose already started");
    }
  }

  @Override
  public void run(Coroutine cycle) {
    started = true;
    atGoal = false;
    reachedPose = Optional.empty();
    double deadline = clock.getAsDouble() + 5;
    double stableSince = Double.NaN;
    double nextUpdate = Double.NEGATIVE_INFINITY;
    Pose2d target = null;
    boolean approaching = false;
    var gains = paths.readFollowerGains();
    if (gains.isEmpty()) {
      Logger.recordOutput("Assist/Result", "FAULT");
      return;
    }

    var initial = poseState.getVelocity().toFieldRelative(poseState.getRotation());
    var lastXY = new Translation2d(initial.vx, initial.vy);
    while (true) {
      if (RobotState.isEStopped() || !poseState.precise()) {
        Logger.recordOutput("Assist/Result", "FAULT");
        return;
      }

      if (manualOverride.getAsBoolean()) {
        Logger.recordOutput("Assist/Result", "MANUAL_OVERRIDE");
        return;
      }

      var pose = poseState.getPose();
      double now = clock.getAsDouble();

      var requested = targetSupplier.get();
      if (requested.isEmpty()) {
        Logger.recordOutput("Assist/Result", "TARGET_LOST");
        return;
      }
      var finalPose = requested.get();
      if (!insideField(finalPose)) {
        Logger.recordOutput("Assist/Result", "FAULT");
        return;
      }
      boolean pending = false;
      if (target == null) {
        target = FieldTransforms.firstTarget(pose, finalPose, approachDistance);
        if (!insideField(target)) {
          Logger.recordOutput("Assist/Result", "FAULT");
          return;
        }
        if (!tracking) {
          Logger.recordOutput("Assist/FinalPose", finalPose);
        }
        approaching = !target.equals(finalPose);
        nextUpdate = now + .10;
        logTarget(target, approaching);
      }

      if (tracking && moved(target, finalPose)) {
        stableSince = Double.NaN;
        pending = now < nextUpdate;
        if (!pending) {
          target = finalPose;
          nextUpdate = now + .10;
          stopFollower();
          logTarget(target, false);
        }
      } else if (approaching && reachedApproach(pose, target)) {
        target = finalPose;
        approaching = false;
        stopFollower();
        logTarget(target, false);
      }

      if (tracking) {
        Logger.recordOutput("Assist/FinalPose", finalPose);
      }
      // 以最新观测判断到位。跟随器本身始终只与上次实际下发的点比较。
      var goal = approaching ? target : finalPose;
      double distance = goal.getTranslation().getDistance(pose.getTranslation());
      double angle = goal.getRotation().minus(pose.getRotation()).getRadians();
      var measured = poseState.getVelocity();
      boolean aligned = distance <= .05 && Math.abs(angle) <= Math.toRadians(2);
      boolean stopped =
          Math.hypot(measured.vx, measured.vy) <= .10 && Math.abs(measured.omega) <= .15;
      boolean within = !approaching && !pending && aligned && stopped;
      if (!within) {
        stableSince = Double.NaN;
      } else if (Double.isNaN(stableSince)) {
        stableSince = now;
      }
      atGoal = now - stableSince >= .15;
      if (atGoal && finishAtGoal.isEmpty()) {
        deadline = Double.POSITIVE_INFINITY;
      }
      if (now >= deadline) {
        Logger.recordOutput("Assist/Result", "TIMEOUT");
        return;
      }

      Logger.recordOutput("Assist/PositionErrorMeters", distance);
      Logger.recordOutput("Assist/HeadingErrorRadians", angle);
      Logger.recordOutput("Assist/AtGoal", atGoal);
      if (atGoal && finishAtGoal.isPresent() && finishAtGoal.get().test(finalPose)) {
        reachedPose = requested;
        Logger.recordOutput("Assist/Result", "SUCCESS");
        return;
      }

      // 原生跟随结束后仍保持。被推离时从实测姿态接续，不清掉上一拍的速度限幅。
      boolean displaced =
          target.getTranslation().getDistance(pose.getTranslation()) > TOLERANCE.distanceMeters()
              || Math.abs(target.getRotation().minus(pose.getRotation()).getRadians())
                  > TOLERANCE.angleRadians();
      if (follower == null || (follower.isFinished() && displaced)) {
        var point = Waypoint.pose(target.getTranslation(), target.getRotation(), constraints);
        var path = PathPlannerPath.fromWaypoints(List.of(point), TOLERANCE);
        follower = paths.createFollower(path, gains.get());
      }
      var request = follower.calculate(pose, measured).toFieldRelative(pose.getRotation());
      if (!Drive.finite(request)) {
        Logger.recordOutput("Assist/Result", "FAULT");
        return;
      }
      var requestedXY = new Translation2d(request.vx, request.vy);
      lastXY = MathUtil.slewRateLimit(lastXY, requestedXY, LOOP_PERIOD_SECONDS, MAX_ACCEL_MPS2);
      var limited = new ChassisVelocities(lastXY.getX(), lastXY.getY(), request.omega);
      drive.runVelocity(limited.toRobotRelative(pose.getRotation()));
      String status = atGoal && finishAtGoal.isEmpty() ? "SUCCESS" : "RUNNING";
      Logger.recordOutput("Assist/Result", status);
      cycle.yield();
    }
  }

  private static boolean moved(Pose2d applied, Pose2d latest) {
    return applied.getTranslation().getDistance(latest.getTranslation()) > .02
        || Math.abs(applied.getRotation().minus(latest.getRotation()).getDegrees()) > .5;
  }

  private void stopFollower() {
    if (follower != null) {
      follower.stop();
      follower = null;
    }
  }

  @Override
  public void onExit() {
    stopFollower();
    atGoal = false;
    drive.stop();
    Logger.recordOutput("Assist/AtGoal", false);
  }

  @Override
  public void onCancel() {
    reachedPose = Optional.empty();
    Logger.recordOutput("Assist/Result", "CANCELLED");
  }

  private boolean insideField(Pose2d point) {
    return Double.isFinite(point.getRotation().getRadians())
        && FieldGeometry.contains(paths.field(), point.getX(), point.getY(), 0);
  }

  private static boolean reachedApproach(Pose2d pose, Pose2d target) {
    return pose.getTranslation().getDistance(target.getTranslation()) <= .10
        && Math.abs(target.getRotation().minus(pose.getRotation()).getDegrees()) <= 5;
  }

  private static void logTarget(Pose2d target, boolean approaching) {
    String stage = approaching ? "APPROACH" : "FINAL";
    Logger.recordOutput("Assist/Stage", stage);
    Logger.recordOutput("Assist/TargetPose", target);
  }

  /** 仅本次配置的到位退出成功后有值，退出停车不会清除。 */
  public Optional<Pose2d> reachedPose() {
    return reachedPose;
  }

  public boolean atGoal() {
    return atGoal;
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "DirectDriveToPose";
  }
}
