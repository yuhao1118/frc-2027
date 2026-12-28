// 每拍推进一个停车段的参考相位。到终点停稳，其余时间按门限速并纠偏。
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
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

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
  private final double nominalKpXy;
  private final double kpXy;
  private final double kpHeading;

  private double phase;
  private int gateIndex;
  private double lastTime;
  private Translation2d lastPosition;
  private Step lastStep;

  // 到门后开始算纠偏时限。漂出停车容差只重置持稳时间。
  private double correctionSince = Double.NaN;
  private double settledSince = Double.NaN;

  public GatedTrajectoryFollower(
      TrajectorySegment segment, TrajectoryConfig model, double kpXy, double kpHeading) {
    this.segment = segment;
    nominalKpXy = model.kpXy();
    this.kpXy = kpXy;
    this.kpHeading = kpHeading;
  }

  /** 一次只跟一段。成功或超时后，由命令停车并丢弃本段跟随器。 */
  public Step step(double now, Pose2d pose, ChassisVelocities measured) {
    var gate = segment.gates().get(gateIndex);
    double dt = 0;
    ChassisVelocities lastVelocity;

    if (lastStep == null) {
      lastVelocity = new ChassisVelocities();
    } else {
      dt = Math.max(0, now - lastTime);
      lastVelocity = lastStep.fieldRelativeVelocity();
      phase = Math.min(phase + progressStep(dt, pose, measured, gate), gate.timeSeconds());
    }

    var target = segment.sample(phase);
    boolean clamped = atGate(gate);
    double error = segment.trackingError(pose.getTranslation(), target.pose.getTranslation());

    if (clamped && Double.isNaN(correctionSince)) {
      correctionSince = now;
    }

    if (now - correctionSince > GATE_CORRECTION_TIMEOUT_SECONDS) {
      return new Step(Status.TIMEOUT, new ChassisVelocities(), phase, true, target, error, null);
    }

    Gate passedGate = null;
    var status = Status.RUNNING;
    ChassisVelocities velocity;

    if (gate.kind() == Kind.SETTLE && clamped && readyToSettle(pose, measured, gate.pose())) {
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

      velocity = calculateVelocity(target, pose, gate, exitSpeed, lastVelocity, dt);

      if (gate.kind() != Kind.SETTLE && canPass(pose, velocity, gate, exitSpeed)) {
        passedGate = gate;
      }
    }

    // 过门可能提前推进相位。日志、跟偏和验障仍使用刚才采样的相位。
    lastStep = new Step(status, velocity, phase, clamped, target, error, passedGate);
    lastTime = now;
    lastPosition = pose.getTranslation();

    if (passedGate != null) {
      phase = gate.timeSeconds();
      gateIndex++;
      correctionSince = Double.NaN;
    }

    return lastStep;
  }

  // 时间只推进到车体可跟上的位置，进度使用标称模型，不随着试调值移动。
  private double progressStep(double dt, Pose2d pose, ChassisVelocities velocity, Gate gate) {
    if (atGate(gate)) {
      return dt;
    }

    // 提前过门会跳到门的时刻。过门后按新相位采样，普通周期直接用上拍的参考。
    var tangent = lastStep.reference();

    if (lastStep.passedGate() != null) {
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
    double reachableSpeed = alongSpeed + speedGain + nominalKpXy * leadMeters;
    double progressRatio = Math.clamp(reachableSpeed / speed, 0, 1);

    return dt * progressRatio;
  }

  private boolean atGate(Gate gate) {
    return phase >= gate.timeSeconds() - TIME_EPSILON;
  }

  // 参考场地速度叠加位姿纠偏。平移按整体向量限幅，分别截两轴会改变方向。
  private ChassisVelocities calculateVelocity(
      PathPlannerTrajectoryState target,
      Pose2d pose,
      Gate gate,
      double exitSpeed,
      ChassisVelocities lastVelocity,
      double dt) {
    var error = target.pose.getTranslation().minus(pose.getTranslation());
    double angle = target.pose.getRotation().minus(pose.getRotation()).getRadians();
    var feedforward = target.fieldSpeeds;
    var velocity = new Translation2d(feedforward.vx, feedforward.vy).plus(error.times(kpXy));
    double speed = velocity.getNorm();
    double omega = feedforward.omega + kpHeading * angle;

    // 极大的在线增益可能令纠偏溢出，不能把无穷大限幅成一条有效的速度请求。
    if (!Double.isFinite(speed) || !Double.isFinite(omega)) {
      return new ChassisVelocities(velocity.getX(), velocity.getY(), omega);
    }

    var limit = gate.approach();
    double acceleration = limit.maxAccelerationMPSSq();
    double maxSpeed = limit.maxVelocityMPS();

    // 普通门到达容差区时就要满足下一区间的限速。停车门按到终点的距离制动。
    if (exitSpeed < maxSpeed) {
      double distance = pose.getTranslation().getDistance(gate.pose().getTranslation());
      double remaining = Math.max(0, distance - PASS_TOLERANCE_METERS);
      maxSpeed =
          Math.min(maxSpeed, Math.sqrt(exitSpeed * exitSpeed + 2 * acceleration * remaining));
    } else if (gate.kind() == Kind.SETTLE && atGate(gate)) {
      maxSpeed = Math.min(maxSpeed, Math.sqrt(2 * acceleration * error.getNorm()));
    }

    if (speed > maxSpeed) {
      velocity = velocity.times(maxSpeed / speed);
    }

    var ramped =
        MathUtil.slewRateLimit(
            new Translation2d(lastVelocity.vx, lastVelocity.vy), velocity, dt, acceleration);
    double change = limit.maxAngularAccelerationRadPerSecSq() * dt;
    omega = Math.clamp(omega, lastVelocity.omega - change, lastVelocity.omega + change);
    omega =
        Math.clamp(
            omega, -limit.maxAngularVelocityRadPerSec(), limit.maxAngularVelocityRadPerSec());
    return new ChassisVelocities(ramped.getX(), ramped.getY(), omega);
  }

  private boolean canPass(Pose2d pose, ChassisVelocities velocity, Gate gate, double exitSpeed) {
    // 八字路线会多次经过同一位置，只在接近本门的时间窗口内放行。
    if (phase < gate.timeSeconds() - ADVANCE_WINDOW_SECONDS
        || Math.hypot(velocity.vx, velocity.vy) > exitSpeed + 1e-9) {
      return false;
    }
    if (gate.kind() == Kind.PASS_WITH_HEADING
        && Math.abs(pose.getRotation().minus(gate.pose().getRotation()).getRadians())
            > SETTLE_ANGLE_RADIANS) {
      return false;
    }

    var target = gate.pose().getTranslation();
    var current = pose.getTranslation();

    // 短步可在两次采样之间过门。定位跳变时仅用当前点。
    return current.getDistance(target) <= PASS_TOLERANCE_METERS
        || (lastPosition != null
            && lastPosition.getDistance(current) <= SWEEP_MAX_STEP_METERS
            && NavigationGrid.distanceToSegment(target, lastPosition, current)
                <= PASS_TOLERANCE_METERS);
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
