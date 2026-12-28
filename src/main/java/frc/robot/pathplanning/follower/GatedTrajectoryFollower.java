// 只跟随一个停车段。每拍先推相位、取参考、算速度，再判断是否通过当前门。
// 跟随器独占进度、上拍观测和持稳计时；调用者只收到这一拍的样本与过门事件。
package frc.robot.pathplanning.follower;

import static frc.robot.pathplanning.input.TrajectoryConfig.ADVANCE_WINDOW_SECONDS;
import static frc.robot.pathplanning.input.TrajectoryConfig.GATE_CORRECTION_TIMEOUT_SECONDS;
import static frc.robot.pathplanning.input.TrajectoryConfig.PASS_TOLERANCE_METERS;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_ANGLE_RADIANS;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_OMEGA_RADIANS_PER_SECOND;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_POSITION_METERS;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_SPEED_METERS_PER_SECOND;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_STABLE_SECONDS;
import static frc.robot.pathplanning.input.TrajectoryConfig.SWEEP_MAX_STEP_METERS;

import com.pathplanner.lib.path.PathConstraints;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import frc.robot.pathplanning.planner.TrajectorySegment;
import frc.robot.pathplanning.planner.TrajectorySegment.Gate;
import frc.robot.pathplanning.planner.TrajectorySegment.Kind;
import frc.robot.pathplanning.planner.TrajectorySegment.Sample;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class GatedTrajectoryFollower {
  public enum Status {
    RUNNING,
    SUCCESS,
    TIMEOUT
  }

  /** passedGate 只在本拍刚通过时有值，停车等待或重复经过同一位置都不会重发。 */
  public record Step(
      Status status,
      ChassisVelocities fieldRelativeVelocity,
      double phaseSeconds,
      boolean clamped,
      Sample reference,
      double errorMeters,
      Gate passedGate) {}

  private static final double TIME_EPSILON = 1e-6;

  private final TrajectorySegment segment;
  private final TrajectoryConfig model;
  private final TrajectoryVelocity velocityControl;
  private final List<Gate> gates;

  private double phase;
  private int gateIndex;
  private double lastTime;
  private Pose2d lastPose;
  private ChassisVelocities lastCommand = new ChassisVelocities();

  // 到门后开始算纠偏时限。漂出停车容差只重置持稳时间。
  private double correctionSince = Double.NaN;
  private double settledSince = Double.NaN;

  public GatedTrajectoryFollower(
      TrajectorySegment segment, TrajectoryConfig model, Gains feedback) {
    this.segment = segment;
    this.model = model;
    gates = segment.gates();
    velocityControl = new TrajectoryVelocity(feedback);
  }

  public Gains feedback() {
    return velocityControl.feedback();
  }

  /** 一次只跟一段。成功或超时后，由命令停车并丢弃本段跟随器。 */
  public Step step(double now, Pose2d pose, ChassisVelocities measured) {
    var gate = gates.get(gateIndex);
    double dt = 0;

    if (lastPose != null) {
      dt = Math.max(0, now - lastTime);
    }

    lastTime = now;
    phase = Math.min(phase + progressStep(dt, pose, measured, gate.approach()), gate.timeSeconds());
    var target = segment.sample(phase);
    boolean clamped = atGate(gate);
    double exitSpeed = exitSpeed(gate);
    var velocity =
        velocityControl.calculate(target, pose, gate, clamped, exitSpeed, lastCommand, dt);
    double error = segment.trackingError(pose.getTranslation(), target.pose().getTranslation());

    if (clamped && Double.isNaN(correctionSince)) {
      correctionSince = now;
    }

    if (now - correctionSince > GATE_CORRECTION_TIMEOUT_SECONDS) {
      return new Step(Status.TIMEOUT, new ChassisVelocities(), phase, true, target, error, null);
    }

    // 过门可能提前推进相位。日志、跟偏和验障仍使用上述同一次采样。
    double sampledPhase = phase;
    Gate passedGate = null;
    var status = Status.RUNNING;

    if (gate.kind() == Kind.SETTLE) {
      if (clamped && stableAtStop(now, pose, measured, gate)) {
        passedGate = gate;
        status = Status.SUCCESS;
      }

      if (!Double.isNaN(settledSince)) {
        velocity = new ChassisVelocities();
      }
    } else if (phase >= gate.timeSeconds() - ADVANCE_WINDOW_SECONDS
        && canPass(pose, velocity, gate, exitSpeed)) {
      // 八字路线会多次回到同一位置，进度接近本门时才检查通过。
      passedGate = gate;
    }

    if (passedGate != null) {
      phase = gate.timeSeconds();
      gateIndex++;
      correctionSince = Double.NaN;
    }

    lastCommand = velocity;
    lastPose = pose;
    return new Step(status, velocity, sampledPhase, clamped, target, error, passedGate);
  }

  // 时间只推进到车体可跟上的位置，进度使用标称模型，不随着试调值移动。
  private double progressStep(
      double dt, Pose2d pose, ChassisVelocities velocity, PathConstraints limits) {
    if (dt <= 0 || atGate(gates.get(gateIndex))) {
      return dt;
    }

    var tangent = segment.sample(phase);
    double speed = tangent.speed();

    if (speed < 1e-6) {
      return dt;
    }

    // 只把沿切线的速度和位置偏差计入进度。横向纠偏再快，也不应把参考点推得更远。
    var measured = velocity.toFieldRelative(pose.getRotation());
    double alongSpeed = (measured.vx * tangent.vx() + measured.vy * tangent.vy()) / speed;
    var offset = pose.getTranslation().minus(tangent.pose().getTranslation());
    double leadMeters = (offset.getX() * tangent.vx() + offset.getY() * tangent.vy()) / speed;

    double speedGain = limits.maxAccelerationMPSSq() * dt;
    double reachableSpeed = alongSpeed + speedGain + model.gains().kpXy() * leadMeters;
    double progressRatio = Math.clamp(reachableSpeed / speed, 0, 1);

    return dt * progressRatio;
  }

  private boolean atGate(Gate gate) {
    return phase >= gate.timeSeconds() - TIME_EPSILON;
  }

  private double exitSpeed(Gate gate) {
    if (gate.kind() == Kind.SETTLE) {
      return Double.POSITIVE_INFINITY;
    }

    return gates.get(gateIndex + 1).approach().maxVelocityMPS();
  }

  private boolean canPass(Pose2d pose, ChassisVelocities velocity, Gate gate, double exitSpeed) {
    if (gate.kind() == Kind.PASS_WITH_HEADING
        && Math.abs(pose.getRotation().minus(gate.pose().getRotation()).getRadians())
            > SETTLE_ANGLE_RADIANS) {
      return false;
    }
    if (Math.hypot(velocity.vx, velocity.vy) > exitSpeed + 1e-9) {
      return false;
    }

    var target = gate.pose().getTranslation();
    var current = pose.getTranslation();

    if (current.getDistance(target) <= PASS_TOLERANCE_METERS) {
      return true;
    }

    // 相邻正常观测的连线也能穿过容差区。位姿跳变不算过门。
    if (lastPose == null) {
      return false;
    }

    var previous = lastPose.getTranslation();

    if (previous.getDistance(current) > SWEEP_MAX_STEP_METERS) {
      return false;
    }

    return NavigationGrid.distanceToSegment(target, previous, current) <= PASS_TOLERANCE_METERS;
  }

  private boolean stableAtStop(double now, Pose2d pose, ChassisVelocities speed, Gate gate) {
    if (!readyToSettle(pose, speed, gate.pose())) {
      settledSince = Double.NaN;
      return false;
    }

    if (Double.isNaN(settledSince)) {
      settledSince = now;
    }

    return now - settledSince >= SETTLE_STABLE_SECONDS;
  }

  // 车速已低、距目标不超过一个持稳窗口的低速行程，而且按实测速度外推也不会漂出。
  private static boolean readyToSettle(Pose2d pose, ChassisVelocities speed, Pose2d goal) {
    var predicted = pose.plus(speed.toTwist2d(SETTLE_STABLE_SECONDS).exp());

    return Math.hypot(speed.vx, speed.vy) <= SETTLE_SPEED_METERS_PER_SECOND
        && Math.abs(speed.omega) <= SETTLE_OMEGA_RADIANS_PER_SECOND
        && pose.getTranslation().getDistance(goal.getTranslation())
            <= SETTLE_SPEED_METERS_PER_SECOND * SETTLE_STABLE_SECONDS
        && Math.abs(goal.getRotation().minus(pose.getRotation()).getRadians())
            <= SETTLE_ANGLE_RADIANS
        && predicted.getTranslation().getDistance(goal.getTranslation()) <= SETTLE_POSITION_METERS
        && Math.abs(goal.getRotation().minus(predicted.getRotation()).getRadians())
            <= SETTLE_ANGLE_RADIANS;
  }
}
