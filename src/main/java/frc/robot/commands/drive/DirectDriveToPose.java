// 按下对位时目标已按联盟换边。先走接近点，再保持最终位姿。
// 只限制首次到位的时间。按住期间被推离目标仍会继续纠偏。
package frc.robot.commands.drive;

import static frc.robot.Constants.LOOP_PERIOD_SECONDS;

import com.pathplanner.lib.config.PathFollowerGains;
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
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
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
  private final Pose2d finalPose;
  private final DoubleSupplier clock;
  private final PathPlannerBridge paths;
  private BooleanSupplier manualOverride = () -> false;
  private double approachDistance;
  private boolean started;
  private double speedLimit = MAX_SPEED_MPS;
  private boolean atGoal;
  private PathFollower follower;

  public DirectDriveToPose(PathPlannerBridge paths, Pose2d target, DoubleSupplier clock) {
    this.paths = paths;
    drive = paths.drive();
    poseState = paths.poseState();
    finalPose = target;
    this.clock = clock;
  }

  public DirectDriveToPose withApproachMeters(double meters) {
    checkConfigurable();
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

  public DirectDriveToPose withSpeedLimit(double metersPerSecond) {
    checkConfigurable();
    if (!Double.isFinite(metersPerSecond) || metersPerSecond <= 0) {
      throw new IllegalArgumentException("Speed limit must be finite and positive");
    }
    speedLimit = Math.min(MAX_SPEED_MPS, metersPerSecond);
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
    var target = FieldTransforms.firstTarget(poseState.getPose(), finalPose, approachDistance);
    boolean approaching = !target.equals(finalPose);
    Logger.recordOutput("Assist/FinalPose", finalPose);
    var gains = paths.followerGains();
    if (gains.isEmpty() || !insideField(finalPose) || !insideField(target)) {
      Logger.recordOutput("Assist/Result", "FAULT");
      return;
    }

    var initial = poseState.getVelocity().toFieldRelative(poseState.getRotation());
    var lastXY = new Translation2d(initial.vx, initial.vy);
    logTarget(target, approaching);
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

      if (approaching && reachedApproach(pose, target)) {
        target = finalPose;
        approaching = false;
        stopFollower();
        logTarget(target, false);
      }

      double distance = target.getTranslation().getDistance(pose.getTranslation());
      double angle = target.getRotation().minus(pose.getRotation()).getRadians();
      var measured = poseState.getVelocity();
      boolean within =
          !approaching
              && distance <= .05
              && Math.abs(angle) <= Math.toRadians(2)
              && Math.hypot(measured.vx, measured.vy) <= .10
              && Math.abs(measured.omega) <= .15;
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

      // 原生跟随结束后仍保持。被推离时从实测姿态接续，不清掉上一拍的速度限幅。
      boolean displaced =
          distance > TOLERANCE.distanceMeters() || Math.abs(angle) > TOLERANCE.angleRadians();
      if (follower == null || (follower.isFinished() && displaced)) {
        follower = follow(target, gains.get());
      }
      var request = follower.calculate(pose, measured).toFieldRelative(pose.getRotation());
      if (!Drive.finite(request)) {
        Logger.recordOutput("Assist/Result", "FAULT");
        return;
      }
      lastXY =
          MathUtil.slewRateLimit(
              lastXY,
              new Translation2d(request.vx, request.vy),
              LOOP_PERIOD_SECONDS,
              MAX_ACCEL_MPS2);
      var limited = new ChassisVelocities(lastXY.getX(), lastXY.getY(), request.omega);
      drive.runVelocity(limited.toRobotRelative(pose.getRotation()));
      Logger.recordOutput("Assist/PositionErrorMeters", distance);
      Logger.recordOutput("Assist/HeadingErrorRadians", angle);
      Logger.recordOutput("Assist/AtGoal", atGoal);
      String status = atGoal ? "SUCCESS" : "RUNNING";
      Logger.recordOutput("Assist/Result", status);
      cycle.yield();
    }
  }

  private PathFollower follow(Pose2d target, PathFollowerGains gains) {
    var model = drive.driveModel();
    var limits =
        new PathConstraints(
            Math.min(speedLimit, model.maxVelocity()), model.maxOmega(), MAX_ANGULAR_ACCEL);
    var point = Waypoint.pose(target.getTranslation(), target.getRotation(), limits);
    var path = PathPlannerPath.fromWaypoints(List.of(point), TOLERANCE);
    return paths.newFollower(path, gains);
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
    return FieldGeometry.contains(paths.field(), point.getX(), point.getY(), 0);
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
