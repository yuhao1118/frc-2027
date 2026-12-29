// 按实测进度跟随整条轨迹。必经点未到就留在该点纠偏，终点还需停稳。
// 跟随器独占进度、上拍观测和持稳计时；调用者只收到这一拍的样本与过门事件。
package frc.robot.pathplanning.follower;

import static frc.robot.pathplanning.input.TrajectoryConfig.GATE_CORRECTION_TIMEOUT_SECONDS;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_STABLE_SECONDS;

import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.planner.TrajectorySegment;
import frc.robot.pathplanning.planner.TrajectorySegment.Gate;
import frc.robot.pathplanning.planner.TrajectorySegment.Kind;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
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

  private final TrajectorySegment segment;
  private final PoseController controller;

  private double phase;
  private int gateIndex;
  private double lastTime;
  private Translation2d lastPosition;
  private Step lastStep;

  // 到门后开始算纠偏时限。漂出停车容差只重置持稳时间。
  private double correctionSince = Double.NaN;
  private double settledSince = Double.NaN;

  public GatedTrajectoryFollower(TrajectorySegment segment, PoseController controller) {
    this.segment = segment;
    this.controller = controller;
  }

  /** 一次只跟一段。成功或超时后，由调用者停车并丢弃本段跟随器。 */
  public Step step(double now, Pose2d pose, ChassisVelocities measured, Pose2d feedbackPose) {
    var gate = segment.gates().get(gateIndex);
    double dt = 0;
    var lastVelocity = new ChassisVelocities();

    if (lastStep != null) {
      dt = Math.max(0, now - lastTime);
      lastVelocity = lastStep.fieldRelativeVelocity();
      double nextPhase = phase + progressStep(dt, pose, measured, gate);
      phase = Math.min(nextPhase, gate.timeSeconds());
    }

    boolean clamped = gate.reached(phase);
    boolean atPass = gate.atPass(phase, pose, lastPosition);
    var target = segment.sample(phase);
    if (clamped && !atPass && gate.kind() != Kind.SETTLE) {
      // 曲线上的经过点有非零速度。等待到位时只保留位姿反馈，不能再推着车往前走。
      var hold = new PathPlannerTrajectoryState();
      hold.timeSeconds = phase;
      hold.pose = new Pose2d(gate.pose().getTranslation(), target.pose.getRotation());
      target = hold;
    }

    double error = pose.getTranslation().getDistance(target.pose.getTranslation());

    if (clamped && Double.isNaN(correctionSince)) {
      correctionSince = now;
    }

    if (now - correctionSince > GATE_CORRECTION_TIMEOUT_SECONDS) {
      return new Step(Status.TIMEOUT, new ChassisVelocities(), phase, true, target, error, null);
    }

    Gate passedGate = null;
    var status = Status.RUNNING;
    ChassisVelocities velocity;

    if (clamped && gate.readyToSettle(pose, measured)) {
      // 停稳计时期间持续给零速，漂出容差即恢复纠偏。
      velocity = new ChassisVelocities();

      if (Double.isNaN(settledSince)) {
        settledSince = now;
      }
      if (now - settledSince >= SETTLE_STABLE_SECONDS) {
        status = Status.SUCCESS;
        passedGate = gate;
      }
    } else {
      settledSince = Double.NaN;
      double exitSpeed = gate.approach().maxVelocityMPS();

      if (gate.kind() != Kind.SETTLE) {
        exitSpeed = segment.gates().get(gateIndex + 1).approach().maxVelocityMPS();
      }

      double maxSpeed = gate.brakingLimit(pose, error, exitSpeed, clamped);
      var demand = controlReference(target, gate, clamped);
      velocity =
          controller.calculate(feedbackPose, demand, lastVelocity, gate.approach(), maxSpeed, dt);

      if (atPass && Math.hypot(velocity.vx, velocity.vy) <= exitSpeed + 1e-9) {
        passedGate = gate;
      }
    }

    lastStep = new Step(status, velocity, phase, clamped, target, error, passedGate);
    lastTime = now;
    lastPosition = pose.getTranslation();

    if (passedGate != null) {
      gateIndex++;
      correctionSince = Double.NaN;
    }

    return lastStep;
  }

  // 控制器只预取当前门以内的角速度。保留本拍的原始样本供下一拍推进进度和日志使用。
  private PathPlannerTrajectoryState controlReference(
      PathPlannerTrajectoryState target, Gate gate, boolean clamped) {
    double leadSeconds = controller.angularVelocityLeadSeconds();
    if (clamped || leadSeconds == 0) {
      return target;
    }

    double sampleTime = Math.min(phase + leadSeconds, gate.timeSeconds());
    var speeds = target.fieldSpeeds;
    double omega = segment.sample(sampleTime).fieldSpeeds.omega;
    var demand = target.copyWithTime(phase);
    demand.fieldSpeeds = new ChassisVelocities(speeds.vx, speeds.vy, omega);
    return demand;
  }

  // 时间只推进到车体可跟上的位置，进度使用标称模型，不随着试调值移动。
  private double progressStep(double dt, Pose2d pose, ChassisVelocities velocity, Gate gate) {
    if (gate.reached(phase)) {
      return dt;
    }

    var tangent = lastStep.reference();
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
    double reachableSpeed = alongSpeed + speedGain + TrajectoryConfig.TRANSLATION_KP * leadMeters;
    double progressRatio = Math.clamp(reachableSpeed / speed, 0, 1);

    return dt * progressRatio;
  }
}
