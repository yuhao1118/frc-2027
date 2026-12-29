// 按下对位时目标已按联盟换边。先走接近点，再保持最终位姿。
// 只限制首次到位的时间。按住期间被推离目标仍会继续纠偏。
package frc.robot.pathplanning.commands;

import static frc.robot.Constants.LOOP_PERIOD_SECONDS;

import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import frc.robot.field.FieldGeometry;
import frc.robot.field.FieldTransforms;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.follower.PoseController;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;

public final class DirectDriveToPose implements Command {
  private final Drive drive;
  private final PoseState poseState;
  private final Pose2d finalPose;
  private final DoubleSupplier clock;
  private final Field field;
  private BooleanSupplier manualOverride = () -> false;
  private double approachDistance;
  private boolean started;
  private boolean atGoal;

  public DirectDriveToPose(
      Drive drive, PoseState poseState, Pose2d target, DoubleSupplier clock, Field field) {
    this.drive = drive;
    this.poseState = poseState;
    this.finalPose = target;
    this.clock = clock;
    this.field = field;
  }

  public DirectDriveToPose withApproachMeters(double meters) {
    checkConfigurable();
    approachDistance = meters;
    return this;
  }

  public DirectDriveToPose withManualOverride(BooleanSupplier override) {
    checkConfigurable();
    manualOverride = Objects.requireNonNull(override);
    return this;
  }

  private void checkConfigurable() {
    if (started) {
      throw new IllegalStateException("Alignment already started");
    }
  }

  @Override
  public void run(Coroutine cycle) {
    started = true;
    double startTime = clock.getAsDouble();
    var target = new PathPlannerTrajectoryState();
    target.pose = FieldTransforms.firstTarget(poseState.getPose(), finalPose, approachDistance);
    boolean approaching = !target.pose.equals(finalPose);
    atGoal = false;
    Logger.recordOutput("Assist/FinalPose", finalPose);

    var controller = new PoseController(LOOP_PERIOD_SECONDS);

    boolean controllerReady = controller.start();
    if (!controllerReady || !insideField(finalPose) || !insideField(target.pose)) {
      Logger.recordOutput("Assist/Result", "FAULT");
      return;
    }

    var model = drive.driveModel();
    var limits = TrajectoryConfig.alignmentLimits(model.maxVelocity(), model.maxOmega());
    var velocity = poseState.getVelocity().toFieldRelative(poseState.getRotation());
    double stableSince = Double.NaN;
    boolean settledOnce = false;
    logTarget(target.pose, approaching);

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

      if (approaching && reachedApproach(pose, target.pose)) {
        target.pose = finalPose;
        approaching = false;
        logTarget(target.pose, false);
      }

      double distance = target.pose.getTranslation().getDistance(pose.getTranslation());
      double angle = target.pose.getRotation().minus(pose.getRotation()).getRadians();
      var measured = poseState.getVelocity();
      double speed = Math.hypot(measured.vx, measured.vy);
      boolean within =
          !approaching && MotionChecks.withinTolerance(distance, angle, speed, measured.omega);

      stableSince = MotionChecks.stableSince(within, stableSince, now);
      atGoal = now - stableSince >= MotionChecks.STABLE_SECONDS;
      settledOnce |= atGoal;

      if (!settledOnce && now - startTime >= MotionChecks.ALIGN_TIMEOUT_SECONDS) {
        Logger.recordOutput("Assist/Result", "TIMEOUT");
        return;
      }

      velocity =
          controller.calculate(
              pose, target, velocity, limits, limits.maxVelocityMPS(), LOOP_PERIOD_SECONDS);

      if (!Double.isFinite(Math.hypot(velocity.vx, velocity.vy))
          || !Double.isFinite(velocity.omega)) {
        Logger.recordOutput("Assist/Result", "FAULT");
        return;
      }

      var robotVelocity = velocity.toRobotRelative(pose.getRotation());
      drive.runVelocity(robotVelocity);
      Logger.recordOutput("Assist/PositionErrorMeters", distance);
      Logger.recordOutput("Assist/HeadingErrorRadians", angle);
      Logger.recordOutput("Assist/AtGoal", atGoal);
      String status = atGoal ? "SUCCESS" : "RUNNING";
      Logger.recordOutput("Assist/Result", status);
      cycle.yield();
    }
  }

  @Override
  public void onExit() {
    atGoal = false;
    drive.stop();
    Logger.recordOutput("Assist/AtGoal", false);
  }

  @Override
  public void onCancel() {
    Logger.recordOutput("Assist/Result", "CANCELLED");
  }

  private boolean insideField(Pose2d point) {
    return FieldGeometry.contains(field, point.getX(), point.getY(), 0);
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
