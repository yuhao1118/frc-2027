// 只跟随一个停车段。每拍先推相位、取参考、算速度，再判断是否通过当前门。
// 跟随器独占进度、上拍观测和持稳计时；调用者只收到这一拍的样本与过门事件。
package frc.robot.pathplanning.follower;

import static frc.robot.pathplanning.input.TrajectoryConfig.ADVANCE_WINDOW_SECONDS;
import static frc.robot.pathplanning.input.TrajectoryConfig.GATE_CORRECTION_TIMEOUT_SECONDS;
import static frc.robot.pathplanning.input.TrajectoryConfig.PASS_TOLERANCE_METERS;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_ANGLE_RADIANS;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_OMEGA_RADIANS_PER_SECOND;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_SPEED_METERS_PER_SECOND;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_STABLE_SECONDS;
import static frc.robot.pathplanning.input.TrajectoryConfig.SWEEP_MAX_STEP_METERS;

import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.planner.TrajectorySegment;
import frc.robot.pathplanning.planner.TrajectorySegment.Gate;
import frc.robot.pathplanning.planner.TrajectorySegment.Kind;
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
      PathPlannerTrajectoryState reference,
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
  private Step previous;

  // 到门后开始算纠偏时限。漂出停车容差只重置持稳时间。
  private double correctionSince = Double.NaN;
  private double settledSince = Double.NaN;

  public GatedTrajectoryFollower(
      TrajectorySegment segment, TrajectoryConfig model, double kpXy, double kpHeading) {
    this.segment = segment;
    this.model = model;
    gates = segment.gates();
    velocityControl = new TrajectoryVelocity(kpXy, kpHeading);
  }

  /** 一次只跟一段。成功或超时后，由命令停车并丢弃本段跟随器。 */
  public Step step(double now, Pose2d pose, ChassisVelocities measured) {
    var gate = gates.get(gateIndex);
    double dt = 0;

    ChassisVelocities previousVelocity;

    if (previous == null) {
      previousVelocity = new ChassisVelocities();
    } else {
      dt = Math.max(0, now - lastTime);
      previousVelocity = previous.fieldRelativeVelocity();
    }

    lastTime = now;
    phase = Math.min(phase + progressStep(dt, pose, measured, gate), gate.timeSeconds());
    var target = segment.sample(phase);
    boolean clamped = atGate(gate);
    double exitSpeed = exitSpeed(gate);
    var velocity =
        velocityControl.calculate(target, pose, gate, clamped, exitSpeed, previousVelocity, dt);
    double error = segment.trackingError(pose.getTranslation(), target.pose.getTranslation());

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

    lastPose = pose;
    previous = new Step(status, velocity, sampledPhase, clamped, target, error, passedGate);
    return previous;
  }

  // 时间只推进到车体可跟上的位置，进度使用标称模型，不随着试调值移动。
  private double progressStep(double dt, Pose2d pose, ChassisVelocities velocity, Gate gate) {
    if (dt <= 0 || atGate(gate)) {
      return dt;
    }

    // 只有提前过门时相位会跳到门上。普通周期直接沿用上拍的参考。
    var tangent = previous.reference();

    if (phase != previous.phaseSeconds()) {
      tangent = segment.sample(phase);
    }

    var speeds = tangent.fieldSpeeds;
    double speed = Math.hypot(speeds.vx, speeds.vy);

    if (speed < 1e-6) {
      return dt;
    }

    // 只把沿切线的速度和位置偏差计入进度。横向纠偏再快，也不应把参考点推得更远。
    var measured = velocity.toFieldRelative(pose.getRotation());
    double alongSpeed = (measured.vx * speeds.vx + measured.vy * speeds.vy) / speed;
    var offset = pose.getTranslation().minus(tangent.pose.getTranslation());
    double leadMeters = (offset.getX() * speeds.vx + offset.getY() * speeds.vy) / speed;

    double speedGain = gate.approach().maxAccelerationMPSSq() * dt;
    double reachableSpeed = alongSpeed + speedGain + model.kpXy() * leadMeters;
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

    var from = lastPose.getTranslation();

    if (from.getDistance(current) > SWEEP_MAX_STEP_METERS) {
      return false;
    }

    return NavigationGrid.distanceToSegment(target, from, current) <= PASS_TOLERANCE_METERS;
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

  // 平移误差和低速滑行各最多 1 cm。车头还要看当前角速度会不会让它漂出角度容差。
  private static boolean readyToSettle(Pose2d pose, ChassisVelocities speed, Pose2d goal) {
    double headingError = goal.getRotation().minus(pose.getRotation()).getRadians();
    double drift = speed.omega * SETTLE_STABLE_SECONDS;

    return Math.hypot(speed.vx, speed.vy) <= SETTLE_SPEED_METERS_PER_SECOND
        && Math.abs(speed.omega) <= SETTLE_OMEGA_RADIANS_PER_SECOND
        && pose.getTranslation().getDistance(goal.getTranslation())
            <= SETTLE_SPEED_METERS_PER_SECOND * SETTLE_STABLE_SECONDS
        && Math.abs(headingError) <= SETTLE_ANGLE_RADIANS
        && Math.abs(headingError - drift) <= SETTLE_ANGLE_RADIANS;
  }
}
