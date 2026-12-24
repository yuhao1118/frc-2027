// 过点门控轨迹跟随：普通路段按时间跟随，遇到 pass/settle 门验收后才推进参考进度。
// 纯算法：只接收时间与位姿/速度依赖，不访问 Drive、CAN、NT 或系统时钟，可回放。
package frc.robot.pathplanning;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import com.pathplanner.lib.path.PathConstraints;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.function.DoubleFunction;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** 单条轨迹的过点门控跟随器；每周期输入位姿与 robot-relative 速度，输出场地相对速度与状态。 */
public final class GatedTrajectoryFollower {

  /** 验收容差：pass 仅用位置；settle 用位置、朝向、速度、角速度与持续时长。 */
  public record Tolerance(
      double positionMeters,
      double angleRadians,
      double speedMetersPerSecond,
      double omegaRadiansPerSecond,
      double stableSeconds) {
    /** pass 容差：只关心位置，其余字段置零不参与判定。 */
    public static Tolerance pass(double positionMeters) {
      return new Tolerance(positionMeters, 0, 0, 0, 0);
    }

    /** settle 容差：位置、朝向、平移速度、角速度同时达标并持续 stableSeconds。 */
    public static Tolerance settle(
        double positionMeters,
        double angleRadians,
        double speedMetersPerSecond,
        double omegaRadiansPerSecond,
        double stableSeconds) {
      return new Tolerance(
          positionMeters, angleRadians, speedMetersPerSecond, omegaRadiansPerSecond, stableSeconds);
    }
  }

  /** 验收类型：pass 进入位置容差即放行；settle 需多条件持续满足。 */
  public enum Kind {
    PASS,
    SETTLE
  }

  /** 一个门：轨迹时间、类型、目标位姿与容差。 */
  public record Gate(
      double timeSeconds, Kind kind, Pose2d pose, Tolerance tolerance, PathConstraints approach) {
    public Gate(double timeSeconds, Kind kind, Pose2d pose, Tolerance tolerance) {
      this(timeSeconds, kind, pose, tolerance, null);
    }
  }

  /** 门容差配置：pass/settle 各按序号配置，越界用默认；末端无 settle 自动补一个。 */
  public record GateConfig(
      List<Tolerance> passes,
      List<Tolerance> settles,
      Tolerance defaultPass,
      Tolerance defaultSettle) {
    private static final double END_EPSILON = 1e-6;

    /** 从轨迹的 pass/settle 事件构建按时间排序的门序列。 */
    public List<Gate> buildGates(Trajectory<SwerveSample> trajectory) {
      var gates = new ArrayList<Gate>();
      gates.addAll(buildKind(trajectory, "pass", Kind.PASS, passes, defaultPass));
      gates.addAll(buildKind(trajectory, "settle", Kind.SETTLE, settles, defaultSettle));
      gates.sort(Comparator.comparingDouble(Gate::timeSeconds));
      appendFinalSettle(trajectory, gates);
      return gates;
    }

    private static List<Gate> buildKind(
        Trajectory<SwerveSample> trajectory,
        String eventName,
        Kind kind,
        List<Tolerance> configured,
        Tolerance fallback) {
      var markers =
          trajectory.getEvents(eventName).stream()
              .sorted(Comparator.comparingDouble(m -> m.timestamp))
              .toList();
      var points = new ArrayList<Gate>();
      for (int i = 0; i < markers.size(); i++) {
        var marker = markers.get(i);
        var tolerance = fallback;
        if (i < configured.size()) {
          tolerance = configured.get(i);
        }
        var pose = trajectory.sampleAt(marker.timestamp, false).orElseThrow().getPose();
        points.add(new Gate(marker.timestamp, kind, pose, tolerance));
      }
      return points;
    }

    // 末端无显式 settle 时补一个，确保最终位置需要验收。
    private void appendFinalSettle(Trajectory<SwerveSample> trajectory, List<Gate> gates) {
      double totalTime = trajectory.getTotalTime();
      boolean hasEndSettle =
          gates.stream()
              .anyMatch(
                  g ->
                      g.kind() == Kind.SETTLE
                          && Math.abs(g.timeSeconds() - totalTime) <= END_EPSILON);
      if (hasEndSettle) {
        return;
      }
      var endPose = trajectory.sampleAt(totalTime, false).orElseThrow().getPose();
      gates.add(new Gate(totalTime, Kind.SETTLE, endPose, defaultSettle));
      gates.sort(Comparator.comparingDouble(Gate::timeSeconds));
    }
  }

  /** 跟随器调参：增益、限速、提前窗口、纠偏超时与扫掠步长上限。 */
  public record Tuning(
      double kpXy,
      double kpHeading,
      double maxSpeedMetersPerSecond,
      double maxAccelMetersPerSecondSquared,
      double angularAccelRadiansPerSecondSquared,
      double advanceWindowSeconds,
      double correctionTimeoutSeconds,
      double sweepMaxStepMeters) {}

  /** 跟随状态：运行中、成功（末端 settle 通过）或纠偏超时。 */
  public enum Status {
    RUNNING,
    SUCCESS,
    TIMEOUT
  }

  /** 两种轨迹只需提供场地位姿与场地速度。 */
  public record Reference(Pose2d pose, ChassisVelocities fieldSpeeds) {}

  /** 单周期输出：场地相对速度、参考进度、当前门序号与是否卡住。 */
  public record Result(
      Status status,
      ChassisVelocities fieldRelativeVelocity,
      double phaseSeconds,
      int gateIndex,
      boolean clamped,
      Pose2d target) {}

  private static final double TIME_EPSILON = 1e-6;

  private final DoubleFunction<Reference> reference;
  private final List<Gate> gates;
  private final Tuning tuning;
  private final double totalTime;
  private final PathConstraints navigation;

  private double phase;
  private int gateIndex;
  private Status status = Status.RUNNING;

  private boolean lastNowSet;
  private double lastNow;
  private Pose2d lastPose;
  private ChassisVelocities lastCommand = new ChassisVelocities();

  // 纠偏超时计时：卡住某门起计，离开卡住状态则重置。
  private boolean correctionActive;
  private double correctionSince;
  private boolean settleTiming;
  private double settleSince;

  public GatedTrajectoryFollower(
      Trajectory<SwerveSample> trajectory, GateConfig config, Tuning tuning) {
    reference =
        time -> {
          var sample = trajectory.sampleAt(time, false).orElseThrow();
          return new Reference(
              sample.getPose(), new ChassisVelocities(sample.vx, sample.vy, sample.omega));
        };
    this.gates = config.buildGates(trajectory);
    this.tuning = tuning;
    totalTime = trajectory.getTotalTime();
    navigation = null;
  }

  /** 单目标动态路线只有终点停车门，包括原地调朝向的零时长参考。 */
  public GatedTrajectoryFollower(
      double duration, Pose2d goal, PathConstraints limits, DoubleFunction<Reference> reference) {
    this(
        duration,
        List.of(
            new Gate(
                duration, Kind.SETTLE, goal, TrajectoryConstants.gateConfig().defaultSettle())),
        limits,
        reference);
  }

  /** 有序门使用建轨后对应的采样时刻，时间窗与扫过判断沿用固定轨迹逻辑。 */
  public GatedTrajectoryFollower(
      double duration,
      List<Gate> gates,
      PathConstraints limits,
      DoubleFunction<Reference> reference) {
    this.gates = List.copyOf(gates);
    this.reference = reference;
    this.totalTime = duration;
    tuning = TrajectoryConstants.pathfindTuning(limits);
    navigation = limits;
  }

  public Result step(double now, Pose2d pose, ChassisVelocities robotRelativeVelocity) {
    if (status != Status.RUNNING) {
      return new Result(
          status, new ChassisVelocities(), phase, gateIndex, false, reference.apply(phase).pose());
    }
    double dt = 0;
    if (lastNowSet) {
      dt = Math.max(0, now - lastNow);
    }
    lastNowSet = true;
    lastNow = now;

    advancePhase(progressStep(dt, pose, robotRelativeVelocity));
    var sample = reference.apply(phase);
    boolean clampedNow = isClampedAtGate();
    // 卡在 settle 门时才按剩余距离降速（要停车）；pass 门让前馈带车流过，不降速。
    boolean convergingToStop =
        clampedNow && gateIndex < gates.size() && gates.get(gateIndex).kind() == Kind.SETTLE;

    var raw = fieldVelocity(sample, pose);
    var command = smooth(raw, convergingToStop, sample.pose(), pose, dt);

    updateTimeout(now, clampedNow);
    if (status == Status.RUNNING) {
      validateGate(now, pose, robotRelativeVelocity, command);
    }

    if (gateIndex >= gates.size()) {
      status = Status.SUCCESS;
    }
    // 终点稳定期间仍占有底盘，让轮组先执行零速度。成功后命令才交还底盘。
    boolean brakingAtEnd = settleTiming && gateIndex == gates.size() - 1;
    if (status != Status.RUNNING || brakingAtEnd) {
      command = new ChassisVelocities();
    }

    lastPose = pose;
    lastCommand = command;
    return new Result(status, command, phase, gateIndex, clampedNow, sample.pose());
  }

  // 动态参考从静止建轨，轮组对准前车辆未必能立刻按模型加速。
  // 仅按沿轨运动修正时钟。横向误差仍由位置反馈和独立的跟偏保护处理。
  private double progressStep(double dt, Pose2d pose, ChassisVelocities velocity) {
    if (navigation == null || dt <= 0 || isClampedAtGate()) return dt;
    var sample = reference.apply(phase);
    var tangent = sample.fieldSpeeds();
    double speed = Math.hypot(tangent.vx, tangent.vy);
    if (speed < 1e-6) return dt;
    var measured = velocity.toFieldRelative(pose.getRotation());
    double along = (measured.vx * tangent.vx + measured.vy * tangent.vy) / speed;
    var delta = pose.getTranslation().minus(sample.pose().getTranslation());
    double lead = (delta.getX() * tangent.vx + delta.getY() * tangent.vy) / speed;
    double reachable = along + approachLimits().maxAccelerationMPSSq() * dt + tuning.kpXy() * lead;
    return dt * Math.clamp(reachable / speed, 0, 1);
  }

  // 只在下一段更慢时提前制动。不能在过门瞬间裁切速度而违反加速度限制。
  private boolean requiresBrakingAtPass() {
    if (navigation == null || gateIndex + 1 >= gates.size()) return false;
    var next = gates.get(gateIndex + 1).approach();
    return next != null && next.maxVelocityMPS() < approachLimits().maxVelocityMPS();
  }

  private PathConstraints approachLimits() {
    if (gateIndex < gates.size() && gates.get(gateIndex).approach() != null)
      return gates.get(gateIndex).approach();
    return navigation;
  }

  private void advancePhase(double dt) {
    double limit = totalTime;
    if (gateIndex < gates.size()) {
      limit = gates.get(gateIndex).timeSeconds();
    }
    phase = Math.min(phase + dt, limit);
  }

  private boolean isClampedAtGate() {
    return gateIndex < gates.size() && phase >= gates.get(gateIndex).timeSeconds() - TIME_EPSILON;
  }

  // 跟随和纠偏都用轨迹速度前馈加位置反馈。进度暂停时，pass 保留过点速度，settle 前馈为零。
  // 终点稳定期间由 step 直接请求零速度。
  private ChassisVelocities fieldVelocity(Reference sample, Pose2d pose) {
    double xError = sample.pose().getX() - pose.getX();
    double yError = sample.pose().getY() - pose.getY();
    double headingError = sample.pose().getRotation().minus(pose.getRotation()).getRadians();
    var velocity = sample.fieldSpeeds();
    return new ChassisVelocities(
        velocity.vx + tuning.kpXy() * xError,
        velocity.vy + tuning.kpXy() * yError,
        velocity.omega + tuning.kpHeading() * headingError);
  }

  // 限速与限加速度：向 settle 停车点收敛时按剩余距离降速，平移合速度与角速度分别限制本周变化量。
  private ChassisVelocities smooth(
      ChassisVelocities raw, boolean convergingToStop, Pose2d target, Pose2d pose, double dt) {
    double maxSpeed = tuning.maxSpeedMetersPerSecond();
    double maxAccel = tuning.maxAccelMetersPerSecondSquared();
    var interval = approachLimits();
    if (interval != null) {
      maxSpeed = Math.min(maxSpeed, interval.maxVelocityMPS());
      maxAccel = Math.min(maxAccel, interval.maxAccelerationMPSSq());
    }
    if (requiresBrakingAtPass()) {
      var gate = gates.get(gateIndex);
      double distance = pose.getTranslation().getDistance(gate.pose().getTranslation());
      double remaining = Math.max(0, distance - gate.tolerance().positionMeters());
      double exit = gates.get(gateIndex + 1).approach().maxVelocityMPS();
      maxSpeed = Math.min(maxSpeed, Math.sqrt(exit * exit + 2 * maxAccel * remaining));
    }
    if (convergingToStop) {
      double remaining = pose.getTranslation().getDistance(target.getTranslation());
      maxSpeed = Math.min(maxSpeed, Math.sqrt(2 * maxAccel * remaining));
    }

    double targetVx = raw.vx;
    double targetVy = raw.vy;
    double targetSpeed = Math.hypot(targetVx, targetVy);
    if (targetSpeed > maxSpeed) {
      double scale = maxSpeed / targetSpeed;
      targetVx *= scale;
      targetVy *= scale;
    }

    // 平移按合速度限制加速度，避免两轴分别限幅改变方向。
    double vx = targetVx;
    double vy = targetVy;
    double deltaSpeed = Math.hypot(targetVx - lastCommand.vx, targetVy - lastCommand.vy);
    if (deltaSpeed > 0) {
      double maxDelta = maxAccel * dt;
      double ramp = 1;
      if (maxDelta < deltaSpeed) {
        ramp = maxDelta / deltaSpeed;
      }
      vx = lastCommand.vx + (targetVx - lastCommand.vx) * ramp;
      vy = lastCommand.vy + (targetVy - lastCommand.vy) * ramp;
    }

    double maxOmegaStep = tuning.angularAccelRadiansPerSecondSquared() * dt;
    double omega =
        Math.clamp(raw.omega, lastCommand.omega - maxOmegaStep, lastCommand.omega + maxOmegaStep);

    if (navigation != null) {
      double maxOmega = navigation.maxAngularVelocityRadPerSec();
      omega = Math.clamp(omega, -maxOmega, maxOmega);
    }
    return new ChassisVelocities(vx, vy, omega);
  }

  private void validateGate(
      double now, Pose2d pose, ChassisVelocities velocity, ChassisVelocities command) {
    if (gateIndex >= gates.size()) {
      return;
    }
    var gate = gates.get(gateIndex);
    // 只在接近当前门的进度窗口内放行，避免回环路线误判后面的门已通过。
    if (phase < gate.timeSeconds() - tuning.advanceWindowSeconds()) {
      return;
    }
    if (gate.kind() == Kind.PASS) {
      double angle = gate.tolerance().angleRadians();
      if (angle > 0
          && Math.abs(pose.getRotation().minus(gate.pose().getRotation()).getRadians()) > angle)
        return;
      if (requiresBrakingAtPass()) {
        double exit = gates.get(gateIndex + 1).approach().maxVelocityMPS();
        if (Math.hypot(command.vx, command.vy) > exit + 1e-9) return;
      }
      if (withinPassTolerance(pose, gate)) {
        passGate(gate);
      }
      return;
    }
    if (readyToSettle(pose, velocity, gate)) {
      if (!settleTiming) {
        settleTiming = true;
        settleSince = now;
      }
      if (now - settleSince >= gate.tolerance().stableSeconds()) {
        passGate(gate);
      }
    } else {
      settleTiming = false;
    }
  }

  private void passGate(Gate gate) {
    // 对齐到门时间，避免继续采样车身后方的旧目标。
    phase = gate.timeSeconds();
    gateIndex++;
    settleTiming = false;
  }

  private boolean withinPassTolerance(Pose2d pose, Gate gate) {
    double tol = gate.tolerance().positionMeters();
    if (pose.getTranslation().getDistance(gate.pose().getTranslation()) <= tol) {
      return true;
    }
    return sweepHits(pose, gate, tol);
  }

  // 窄容差扫掠：相邻正常观测连线穿过容差区也算经过；大幅跳变不扫掠。
  private boolean sweepHits(Pose2d pose, Gate gate, double tol) {
    if (lastPose == null) {
      return false;
    }
    double step = lastPose.getTranslation().getDistance(pose.getTranslation());
    if (step > tuning.sweepMaxStepMeters()) {
      return false;
    }
    double distance =
        pointToSegmentDistance(
            gate.pose().getTranslation(), lastPose.getTranslation(), pose.getTranslation());
    return distance <= tol;
  }

  static double pointToSegmentDistance(Translation2d point, Translation2d a, Translation2d b) {
    double dx = b.getX() - a.getX();
    double dy = b.getY() - a.getY();
    double lenSq = dx * dx + dy * dy;
    if (lenSq <= TIME_EPSILON) {
      return point.getDistance(a);
    }
    double t = ((point.getX() - a.getX()) * dx + (point.getY() - a.getY()) * dy) / lenSq;
    t = Math.clamp(t, 0, 1);
    var closest = new Translation2d(a.getX() + t * dx, a.getY() + t * dy);
    return point.getDistance(closest);
  }

  private boolean readyToSettle(Pose2d pose, ChassisVelocities velocity, Gate gate) {
    var tol = gate.tolerance();
    boolean slowEnough =
        Math.hypot(velocity.vx, velocity.vy) <= tol.speedMetersPerSecond()
            && Math.abs(velocity.omega) <= tol.omegaRadiansPerSecond();
    if (!slowEnough || !withinPoseTolerance(pose, gate)) {
      return false;
    }
    if (gateIndex < gates.size() - 1) {
      return true;
    }

    // 终点不提前放行。按当前车体速度再走一个稳定窗口，预期会越界时继续纠偏。
    if (!isClampedAtGate()) {
      return false;
    }
    double seconds = tol.stableSeconds();
    // 高速制动后定位仍可能收敛。动态停车先纠到一个稳定窗口的低速行程内，
    // 给估计偏差留余量，再开始原有的零输出、速度和预测检查。
    if (navigation != null
        && pose.getTranslation().getDistance(gate.pose().getTranslation())
            > tol.speedMetersPerSecond() * seconds) return false;
    var motion =
        new Twist2d(velocity.vx * seconds, velocity.vy * seconds, velocity.omega * seconds);
    return withinPoseTolerance(pose.plus(motion.exp()), gate);
  }

  private static boolean withinPoseTolerance(Pose2d pose, Gate gate) {
    var tol = gate.tolerance();
    double posError = pose.getTranslation().getDistance(gate.pose().getTranslation());
    double angleError = gate.pose().getRotation().minus(pose.getRotation()).getRadians();
    return posError <= tol.positionMeters() && Math.abs(angleError) <= tol.angleRadians();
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
    if (now - correctionSince > tuning.correctionTimeoutSeconds()) {
      status = Status.TIMEOUT;
    }
  }
}
