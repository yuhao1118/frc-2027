// 按下时冻结目标轴。驾驶员控制沿轴进退，底盘只校正侧偏和车头。
// 到线允许纵向运动，不能作为最终到位或机构动作的许可。
package frc.robot.pathplanning.commands;

import static frc.robot.Constants.LOOP_PERIOD_SECONDS;

import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.execution.MotionChecks.Alignment;
import frc.robot.pathplanning.follower.PoseController;
import frc.robot.pathplanning.input.TrajectoryConfig;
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
import org.wpilib.math.geometry.Pose2d;

public final class DirectDriveAlongLine implements Command {
  private final Drive drive;
  private final PoseState poseState;
  private final Pose2d target;
  private final DoubleSupplier clock;
  private Supplier<DriveRequest> driver;
  private boolean started;

  public DirectDriveAlongLine(
      Drive drive, PoseState poseState, Pose2d target, DoubleSupplier clock) {
    this.drive = drive;
    this.poseState = poseState;
    this.target = target;
    this.clock = clock;
  }

  /** 每拍从同一份驾驶请求判断接管和沿轴速度。 */
  public DirectDriveAlongLine withDriverInput(Supplier<DriveRequest> input) {
    if (started) {
      throw new IllegalStateException("Alignment already started");
    }

    driver = Objects.requireNonNull(input);
    return this;
  }

  @Override
  public void run(Coroutine cycle) {
    started = true;
    var alignment = new Alignment(clock.getAsDouble());
    boolean onLine = false;
    Logger.recordOutput("Assist/Stage", "LATERAL");
    Logger.recordOutput("Assist/TargetPose", target);
    Logger.recordOutput("Assist/AtGoal", false);

    if (driver == null) {
      Logger.recordOutput("Assist/Result", "FAULT");
      return;
    }

    var axis = target.getRotation();
    var model = drive.driveModel();
    var limits = TrajectoryConfig.alignmentLimits(model.maxVelocity(), model.maxOmega());
    var initial = poseState.getVelocity().toFieldRelative(poseState.getRotation());
    var velocity = initial.toRobotRelative(axis);
    Logger.recordOutput("Assist/Result", "RUNNING");

    while (true) {
      var input = driver.get();

      if (input == null || !input.connected() || !poseState.precise()) {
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
      boolean within =
          MotionChecks.withinTolerance(
              Math.abs(lateralError), angle, Math.abs(measured.vy), measured.omega);
      double now = clock.getAsDouble();

      // 已经对齐后再偏出，才给这次纠偏一段完整的时间。
      if (onLine && !within) {
        alignment = new Alignment(now);
      }

      onLine = alignment.update(now, within);

      if (alignment.timedOut(now)) {
        Logger.recordOutput("Assist/Result", "TIMEOUT");
        return;
      }

      var joystick = input.velocityIn(model, axis);
      velocity =
          PoseController.alongLine(
              velocity, joystick.vx, offset, input.speedScale(), limits, LOOP_PERIOD_SECONDS);
      var robotVelocity = velocity.toRobotRelative(offset.getRotation());
      drive.runVelocity(robotVelocity);
      Logger.recordOutput("Assist/LateralErrorMeters", lateralError);
      Logger.recordOutput("Assist/HeadingErrorRadians", angle);
      Logger.recordOutput("Assist/OnLine", onLine);
      cycle.yield();
    }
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
