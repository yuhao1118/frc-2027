// 闭环响应试验。每次只执行定角序列、前进或后退中的一项。
// 使用传感器与起步方向计算行程。试验不会重置位姿，也不修改电机参数。
package frc.robot.commands.drive;

import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Set;
import java.util.function.BiPredicate;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class DriveResponse implements Command {
  public enum Maneuver {
    STEER(0, 12),
    FORWARD(1, 8),
    REVERSE(-1, 8);

    private final int travelSign;
    private final double timeoutSeconds;

    Maneuver(int travelSign, double timeoutSeconds) {
      this.travelSign = travelSign;
      this.timeoutSeconds = timeoutSeconds;
    }
  }

  private static final double[] ANGLES_DEGREES = {0, 15, -15, 0, 60, 0, -60, 0};
  private static final double DISTANCE_METERS = 2;
  private static final double STABLE_SECONDS = .15;

  private final Maneuver maneuver;
  private final Drive drive;
  private final PoseState state;
  private final BiPredicate<Translation2d, Translation2d> canTraverse;
  private final DoubleSupplier clock;

  private Pose2d start;
  private double stableSince;
  private int angleIndex;
  private String result;

  public DriveResponse(
      Maneuver maneuver,
      Drive drive,
      PoseState state,
      BiPredicate<Translation2d, Translation2d> canTraverse,
      DoubleSupplier clock) {
    this.maneuver = maneuver;
    this.drive = drive;
    this.state = state;
    this.canTraverse = canTraverse;
    this.clock = clock;
  }

  @Override
  public void run(Coroutine cycle) {
    start = state.getPose();
    double started = clock.getAsDouble();
    stableSince = Double.NaN;
    angleIndex = 0;
    result = "RUNNING";
    Logger.recordOutput("Response/Test", maneuver.name());
    Logger.recordOutput("Response/Result", result);
    Logger.recordOutput("Response/Start", start);
    Logger.recordOutput("Response/TargetMeters", DISTANCE_METERS * maneuver.travelSign);

    if (!state.precise() || !stationary() || !hasClearCorridor()) {
      result = "NOT_READY";
      return;
    }

    if (!drive.feedbackRatesReady()) {
      result = "FEEDBACK_FAULT";
      return;
    }

    while (true) {
      double now = clock.getAsDouble();
      double elapsed = now - started;
      Logger.recordOutput("Response/Elapsed", elapsed);

      if (!(elapsed >= 0 && elapsed < maneuver.timeoutSeconds)) {
        result = "TIMEOUT";
        return;
      }

      if (!drive.closedLoopFeedbackReady(now, elapsed >= .10)) {
        result = "FEEDBACK_FAULT";
        return;
      }

      var pose = state.getPose();
      var offset = pose.relativeTo(start);
      Logger.recordOutput("Response/TravelMeters", offset.getX());
      Logger.recordOutput("Response/LateralMeters", offset.getY());

      var position = pose.getTranslation();
      boolean onHeading = Math.abs(offset.getRotation().getDegrees()) <= 8;
      if (!onHeading || !canTraverse.test(position, position)) {
        result = "OUT_OF_BOUNDS";
        return;
      }

      boolean keepRunning =
          switch (maneuver) {
            case STEER -> runAngleSequence(offset, elapsed);
            case FORWARD, REVERSE -> driveStraight(offset, elapsed);
          };

      if (!keepRunning) {
        return;
      }

      cycle.yield();

      if (!state.precise()) {
        result = "FEEDBACK_FAULT";
        return;
      }
    }
  }

  // 地图已扣除车体。双向保留停车余量，并检查横向偏差两边的完整走廊。
  private boolean hasClearCorridor() {
    for (double y : new double[] {-.15, 0, .15}) {
      var from = point(-.15 * maneuver.travelSign, y);
      var to = point((DISTANCE_METERS + .35) * maneuver.travelSign, y);
      if (!canTraverse.test(from, to)) {
        return false;
      }
    }

    return true;
  }

  private Translation2d point(double x, double y) {
    return start.plus(new Transform2d(x, y, Rotation2d.ZERO)).getTranslation();
  }

  private boolean stationary() {
    var speed = state.getVelocity();
    return Math.hypot(speed.vx, speed.vy) <= .05 && Math.abs(speed.omega) <= .08;
  }

  private boolean runAngleSequence(Pose2d offset, double elapsed) {
    if (!(offset.getTranslation().getNorm() <= .1)) {
      result = "OUT_OF_BOUNDS";
      return false;
    }

    double target = ANGLES_DEGREES[angleIndex];
    var angle = Rotation2d.fromDegrees(target);

    Logger.recordOutput("Response/Step", angleIndex);
    Logger.recordOutput("Response/Degrees", target);
    if (updateStability(drive.anglesSettled(angle) && stationary(), elapsed)) {
      angleIndex++;

      if (angleIndex == ANGLES_DEGREES.length) {
        result = "COMPLETE";
        return false;
      }

      stableSince = Double.NaN;
    }

    drive.pointModules(angle);
    return true;
  }

  private boolean driveStraight(Pose2d offset, double elapsed) {
    double progress = offset.getX() * maneuver.travelSign;

    boolean inCorridor =
        Math.abs(offset.getY()) <= .15 && progress >= -.10 && progress <= DISTANCE_METERS + .12;
    if (!inCorridor) {
      result = "OUT_OF_BOUNDS";
      return false;
    }

    var speed = state.getVelocity();

    boolean speedSafe = Math.hypot(speed.vx, speed.vy) <= 1.3 && Math.abs(speed.omega) < .6;
    if (!speedSafe) {
      result = "UNSTABLE";
      return false;
    }

    double remaining = DISTANCE_METERS - progress;
    if (updateStability(Math.abs(remaining) <= .03 && stationary(), elapsed)) {
      result = "COMPLETE";
      return false;
    }

    // 正反向各自单次启动，接近终点时缩短步长，绝不自动掉头。
    double speedLimit = Math.min(1, elapsed * 1.5);
    double requestedSpeed = maneuver.travelSign * Math.clamp(remaining * 2.5, 0, speedLimit);
    Logger.recordOutput("Response/SpeedMps", requestedSpeed);
    var startFrameVelocity = new ChassisVelocities(requestedSpeed, 0, 0);
    var robotVelocity = startFrameVelocity.toRobotRelative(offset.getRotation());
    drive.runVelocity(robotVelocity);

    return true;
  }

  private boolean updateStability(boolean withinTolerance, double elapsed) {
    if (!withinTolerance) {
      stableSince = Double.NaN;
      return false;
    }

    if (Double.isNaN(stableSince)) {
      stableSince = elapsed;
    }
    return elapsed - stableSince >= STABLE_SECONDS;
  }

  String result() {
    return result;
  }

  @Override
  public void onExit() {
    drive.stop();
    Logger.recordOutput("Response/SpeedMps", 0.);
    Logger.recordOutput("Response/Result", result);
  }

  @Override
  public void onCancel() {
    result = "CANCELLED";
    Logger.recordOutput("Response/Result", result);
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "DriveResponse";
  }
}
