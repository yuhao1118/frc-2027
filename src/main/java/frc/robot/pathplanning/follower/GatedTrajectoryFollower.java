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
import java.util.OptionalDouble;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class GatedTrajectoryFollower {
  public enum Status {
    RUNNING,
    SUCCESS,
    TIMEOUT
  }

  public record Step(
      Status status,
      ChassisVelocities fieldRelativeVelocity,
      double phaseSeconds,
      int gateNumber,
      boolean clamped,
      Sample reference,
      double errorMeters,
      boolean gatePassed) {}

  private static final double TIME_EPSILON = 1e-6;

  private final TrajectorySegment segment;
  private final TrajectoryConfig model;
  private final TrajectoryVelocity velocityControl;
  private final List<Gate> gates;

  private double phase;
  private int gateIndex;
  private Status status = Status.RUNNING;

  private boolean lastNowSet;
  private double lastNow;
  private Pose2d lastPose;
  private final ChassisVelocities lastCommand = new ChassisVelocities();

  // 参考点已到门、车还没过门时开始计纠偏超时。停车门的持稳时间另算。
  private boolean correctionActive;
  private double correctionSince;
  private boolean settleTiming;
  private double settleSince;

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

  public Step step(double now, Pose2d pose, ChassisVelocities measured) {
    if (status != Status.RUNNING) {
      return stoppedStep();
    }

    var gate = gates.get(gateIndex);
    double dt = elapsed(now);
    double advance = progressStep(dt, pose, measured, gate.approach());
    phase = Math.min(phase + advance, gate.timeSeconds());

    // 判门可能把内部相位前移，检查和日志始终使用这次采样。
    double sampledPhase = phase;
    var target = segment.sample(sampledPhase);
    boolean clamped = atGate(gate);
    var exit = slowerExit(gate);
    var velocity = velocityControl.calculate(target, pose, gate, clamped, exit, lastCommand, dt);
    double error = segment.trackingError(pose.getTranslation(), target.pose().getTranslation());

    if (!TrajectoryVelocity.isFinite(velocity)) {
      return new Step(
          status, velocity, sampledPhase, gate.number() - 1, clamped, target, error, false);
    }

    boolean passed = checkGate(now, pose, measured, velocity, gate, clamped, exit);

    if (status != Status.RUNNING || settleTiming) {
      velocity = new ChassisVelocities();
    }

    lastCommand.vx = velocity.vx;
    lastCommand.vy = velocity.vy;
    lastCommand.omega = velocity.omega;
    lastPose = pose;

    int gateNumber = gate.number() - 1;

    if (passed) {
      gateNumber = gate.number();
    }

    return new Step(status, velocity, sampledPhase, gateNumber, clamped, target, error, passed);
  }

  private double elapsed(double now) {
    double dt = 0;

    if (lastNowSet) {
      dt = Math.max(0, now - lastNow);
    }

    lastNowSet = true;
    lastNow = now;
    return dt;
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

  private OptionalDouble slowerExit(Gate gate) {
    if (gateIndex + 1 == gates.size()) {
      return OptionalDouble.empty();
    }

    double next = gates.get(gateIndex + 1).approach().maxVelocityMPS();

    if (next < gate.approach().maxVelocityMPS()) {
      return OptionalDouble.of(next);
    }

    return OptionalDouble.empty();
  }

  private boolean checkGate(
      double now,
      Pose2d pose,
      ChassisVelocities measured,
      ChassisVelocities velocity,
      Gate gate,
      boolean clamped,
      OptionalDouble exit) {
    updateTimeout(now, clamped);

    if (status == Status.TIMEOUT) {
      return false;
    }

    // 路线绕回同一地点时，车可能提前经过门区。轨迹进度也接近这道门时才判定通过。
    if (phase < gate.timeSeconds() - ADVANCE_WINDOW_SECONDS) {
      return false;
    }

    if (gate.kind() == Kind.SETTLE) {
      if (!stableAtStop(now, pose, measured, gate, clamped)) {
        return false;
      }
    } else if (!canPass(pose, velocity, gate, exit)) {
      return false;
    }

    phase = gate.timeSeconds();
    gateIndex++;
    settleTiming = false;

    if (gateIndex == gates.size()) {
      status = Status.SUCCESS;
    }

    return true;
  }

  private boolean canPass(Pose2d pose, ChassisVelocities velocity, Gate gate, OptionalDouble exit) {
    if (gate.kind() == Kind.PASS_WITH_HEADING
        && Math.abs(pose.getRotation().minus(gate.pose().getRotation()).getRadians())
            > SETTLE_ANGLE_RADIANS) {
      return false;
    }
    if (exit.isPresent() && Math.hypot(velocity.vx, velocity.vy) > exit.getAsDouble() + 1e-9) {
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

  private boolean stableAtStop(
      double now, Pose2d pose, ChassisVelocities measured, Gate gate, boolean clamped) {
    if (!clamped || !readyToSettle(pose, measured, gate)) {
      settleTiming = false;
      return false;
    }

    if (!settleTiming) {
      settleTiming = true;
      settleSince = now;
    }

    return now - settleSince >= SETTLE_STABLE_SECONDS;
  }

  private boolean readyToSettle(Pose2d pose, ChassisVelocities velocity, Gate gate) {
    if (Math.hypot(velocity.vx, velocity.vy) > SETTLE_SPEED_METERS_PER_SECOND
        || Math.abs(velocity.omega) > SETTLE_OMEGA_RADIANS_PER_SECOND
        || !withinPoseTolerance(pose, gate)) {
      return false;
    }

    // 进入一个稳定窗口内的低速行程，且按实测速度再走一个窗口也不会出界。
    if (pose.getTranslation().getDistance(gate.pose().getTranslation())
        > SETTLE_SPEED_METERS_PER_SECOND * SETTLE_STABLE_SECONDS) {
      return false;
    }

    var motion =
        new Twist2d(
            velocity.vx * SETTLE_STABLE_SECONDS,
            velocity.vy * SETTLE_STABLE_SECONDS,
            velocity.omega * SETTLE_STABLE_SECONDS);
    return withinPoseTolerance(pose.plus(motion.exp()), gate);
  }

  private static boolean withinPoseTolerance(Pose2d pose, Gate gate) {
    double posError = pose.getTranslation().getDistance(gate.pose().getTranslation());
    double angleError = gate.pose().getRotation().minus(pose.getRotation()).getRadians();
    return posError <= SETTLE_POSITION_METERS && Math.abs(angleError) <= SETTLE_ANGLE_RADIANS;
  }

  private void updateTimeout(double now, boolean clampedNow) {
    if (!clampedNow) {
      correctionActive = false;
      return;
    }

    if (!correctionActive) {
      correctionActive = true;
      correctionSince = now;
    }

    if (now - correctionSince > GATE_CORRECTION_TIMEOUT_SECONDS) {
      status = Status.TIMEOUT;
    }
  }

  private Step stoppedStep() {
    var target = new Sample(lastPose, 0, 0, 0);
    return new Step(
        status,
        new ChassisVelocities(),
        phase,
        segment.firstNumber() + gateIndex - 1,
        false,
        target,
        0,
        false);
  }
}
