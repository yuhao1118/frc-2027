// 固定目标可先走接近点，动态目标直接跟踪最新位姿。到位后继续保持。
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
  private static final EndTolerance REFRESH_THRESHOLD = new EndTolerance(.02, Math.toRadians(.5));
  private EndTolerance endTolerance = new EndTolerance(.01, Math.toRadians(1.5));
  private EndTolerance stopTolerance = new EndTolerance(.05, Math.toRadians(2));
  private final Drive drive;
  private final PoseState poseState;
  private Supplier<Optional<Pose2d>> targetSupplier = Optional::empty;
  private boolean tracking;
  private final DoubleSupplier clock;
  private final PathPlannerBridge bridge;
  private BooleanSupplier manualOverride = () -> false;
  private double approachDistance;
  private boolean started;
  private PathConstraints constraints;
  private boolean atGoal;
  private PathFollower follower;

  public DirectDriveToPose(PathPlannerBridge bridge, DoubleSupplier clock) {
    this.bridge = bridge;
    drive = bridge.drive();
    poseState = bridge.poseState();
    var limits = drive.limits();
    constraints =
        new PathConstraints(
            Math.min(MAX_SPEED_MPS, limits.maxVelocity()), limits.maxOmega(), MAX_ANGULAR_ACCEL);
    this.clock = clock;
  }

  public DirectDriveToPose withGoalPose(Pose2d goal) {
    checkConfigurable();
    var fixed = Optional.of(goal);
    targetSupplier = () -> fixed;
    tracking = false;
    return this;
  }

  /** 每拍读取场地坐标目标，持续保持到取消或失去目标。 */
  public DirectDriveToPose withGoalPose(Supplier<Optional<Pose2d>> target) {
    checkConfigurable();
    if (approachDistance > 0) {
      throw new IllegalStateException("Moving targets have no fixed approach point");
    }
    targetSupplier = Objects.requireNonNull(target);
    tracking = true;
    return this;
  }

  /** 原生跟随器结束及保持时重新纠偏的边界。动态跟踪时各项以实测容差为上限。 */
  public DirectDriveToPose withEndTolerance(EndTolerance tolerance) {
    checkConfigurable();
    endTolerance = Objects.requireNonNull(tolerance);
    return this;
  }

  /** atGoal 的实测位姿容差，达到后仍保持对位。 */
  public DirectDriveToPose withStopTolerance(EndTolerance tolerance) {
    checkConfigurable();
    stopTolerance = Objects.requireNonNull(tolerance);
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
    double deadline = clock.getAsDouble() + 5;
    double stableSince = Double.NaN;
    // 动态目标已移出实测容差时，更新门槛和跟随器都不能提前判为到位。
    var refresh = limitedByStopTolerance(REFRESH_THRESHOLD);
    var followerTolerance = tracking ? limitedByStopTolerance(endTolerance) : endTolerance;
    double nextUpdate = Double.NEGATIVE_INFINITY;
    Pose2d target = null;
    boolean approaching = false;
    var gains = bridge.readFollowerGains();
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

      if (tracking && !PathPlannerBridge.withinTolerance(finalPose.relativeTo(target), refresh)) {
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
      var error = goal.relativeTo(pose);
      var measured = poseState.getVelocity();
      boolean aligned = PathPlannerBridge.withinTolerance(error, stopTolerance);
      boolean stopped =
          Math.hypot(measured.vx, measured.vy) <= .10 && Math.abs(measured.omega) <= .15;
      boolean within = !approaching && !pending && aligned && stopped;
      if (!within) {
        stableSince = Double.NaN;
      } else if (Double.isNaN(stableSince)) {
        stableSince = now;
      }
      atGoal = now - stableSince >= .15;
      if (atGoal) {
        deadline = Double.POSITIVE_INFINITY;
      }
      if (now >= deadline) {
        Logger.recordOutput("Assist/Result", "TIMEOUT");
        return;
      }

      Logger.recordOutput("Assist/PositionErrorMeters", error.getTranslation().getNorm());
      Logger.recordOutput("Assist/HeadingErrorRadians", error.getRotation().getRadians());
      Logger.recordOutput("Assist/AtGoal", atGoal);
      // 原生跟随结束后仍保持。被推离时从实测姿态接续，不清掉上一拍的速度限幅。
      if (follower == null
          || (follower.isFinished()
              && !PathPlannerBridge.withinTolerance(target.relativeTo(pose), followerTolerance))) {
        var point = Waypoint.pose(target.getTranslation(), target.getRotation(), constraints);
        var path = PathPlannerPath.fromWaypoints(List.of(point), followerTolerance);
        follower = bridge.createFollower(path, gains.get());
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
      String status = atGoal ? "SUCCESS" : "RUNNING";
      Logger.recordOutput("Assist/Result", status);
      cycle.yield();
    }
  }

  private EndTolerance limitedByStopTolerance(EndTolerance requested) {
    return new EndTolerance(
        Math.min(requested.distanceMeters(), stopTolerance.distanceMeters()),
        Math.min(requested.angleRadians(), stopTolerance.angleRadians()));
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
    Logger.recordOutput("Assist/Result", "CANCELLED");
  }

  private boolean insideField(Pose2d point) {
    return Double.isFinite(point.getRotation().getRadians())
        && FieldGeometry.contains(bridge.field(), point.getX(), point.getY(), 0);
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
