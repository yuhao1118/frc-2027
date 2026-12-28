// 按下对位时目标已按联盟换边。先走接近点，再保持最终位姿。
// 只限制首次到位的时间。按住期间被推离目标仍会继续纠偏。
package frc.robot.commands.drive;

import frc.robot.field.FieldGeometry;
import frc.robot.field.FieldTransforms;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class DirectDriveToPose implements Command {
  private final Drive drive;
  private final PoseState poseState;
  private final Pose2d finalPose;
  private final DoubleSupplier clock;
  private final BooleanSupplier manualOverride;
  private final Field field;
  private final double approachDistance;
  private boolean atGoal;

  public DirectDriveToPose(
      Drive drive,
      PoseState poseState,
      Pose2d target,
      DoubleSupplier clock,
      BooleanSupplier manualOverride,
      Field field,
      double approachDistance) {
    this.drive = drive;
    this.poseState = poseState;
    this.finalPose = target;
    this.clock = clock;
    this.manualOverride = manualOverride;
    this.field = field;
    this.approachDistance = approachDistance;
  }

  @Override
  public void run(Coroutine cycle) {
    double started = clock.getAsDouble();
    var target = FieldTransforms.firstTarget(poseState.getPose(), finalPose, approachDistance);
    boolean approaching = !target.equals(finalPose);
    atGoal = false;
    Logger.recordOutput("Assist/FinalPose", finalPose);

    if (!insideField(finalPose) || !insideField(target)) {
      recordResult("FAULT");
      return;
    }

    var velocity = poseState.getVelocity().toFieldRelative(poseState.getRotation());
    double stableSince = Double.NaN;
    boolean settledOnce = false;
    logTarget(target, approaching);

    while (true) {
      if (!poseState.precise()) {
        recordResult("FAULT");
        return;
      }

      if (manualOverride.getAsBoolean()) {
        recordResult("MANUAL_OVERRIDE");
        return;
      }

      var pose = poseState.getPose();
      double now = clock.getAsDouble();

      if (approaching && reachedApproach(pose, target)) {
        target = finalPose;
        approaching = false;
        logTarget(target, false);
      }

      var error = target.getTranslation().minus(pose.getTranslation());
      double angle = target.getRotation().minus(pose.getRotation()).getRadians();
      var measured = poseState.getVelocity();
      boolean within =
          !approaching
              && DriveCommands.withinTolerance(
                  error.getNorm(), angle, Math.hypot(measured.vx, measured.vy), measured.omega);

      stableSince = DriveCommands.stableSince(within, stableSince, now);
      atGoal = now - stableSince >= DriveCommands.STABLE_SECONDS;
      settledOnce |= atGoal;

      if (!settledOnce && now - started >= DriveCommands.ALIGN_TIMEOUT_SECONDS) {
        recordResult("TIMEOUT");
        return;
      }

      velocity = calculateVelocity(error, angle, velocity);
      drive.runVelocity(velocity.toRobotRelative(pose.getRotation()));
      Logger.recordOutput("Assist/PositionErrorMeters", error.getNorm());
      Logger.recordOutput("Assist/HeadingErrorRadians", angle);
      Logger.recordOutput("Assist/AtGoal", atGoal);
      String status = atGoal ? "SUCCESS" : "RUNNING";
      recordResult(status);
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
    recordResult("CANCELLED");
  }

  private boolean insideField(Pose2d point) {
    return FieldGeometry.contains(field, point.getX(), point.getY(), 0);
  }

  private static boolean reachedApproach(Pose2d pose, Pose2d target) {
    return pose.getTranslation().getDistance(target.getTranslation()) <= .10
        && Math.abs(target.getRotation().minus(pose.getRotation()).getDegrees()) <= 5;
  }

  private ChassisVelocities calculateVelocity(
      Translation2d error, double angle, ChassisVelocities previous) {
    var velocity = error.times(Drive.TRANSLATION_KP);
    double speed = velocity.getNorm();
    double limit = Math.min(DriveCommands.MAX_SPEED_MPS, drive.driveModel().maxVelocity());

    if (speed > limit) {
      velocity = velocity.times(limit / speed);
    }

    return DriveCommands.ramp(drive, previous, velocity.getX(), velocity.getY(), angle);
  }

  private static void logTarget(Pose2d target, boolean approaching) {
    String stage = approaching ? "APPROACH" : "FINAL";
    Logger.recordOutput("Assist/Stage", stage);
    Logger.recordOutput("Assist/TargetPose", target);
  }

  private static void recordResult(String result) {
    Logger.recordOutput("Assist/Result", result);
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
    return "DriveToPose";
  }
}
