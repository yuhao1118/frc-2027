// 过点门控轨迹跟随：普通路段按时间跟随，遇到 pass/settle 门验收后才推进参考进度。
// 纯算法：只接收时间与位姿/速度依赖，不访问 Drive、CAN、NT 或系统时钟，可回放。
package frc.robot.pathplanning;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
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
  public record Gate(double timeSeconds, Kind kind, Pose2d pose, Tolerance tolerance) {}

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

  /** 跟随状态。受阻耗尽唯一重试机会时与原有的卡门超时分开报告。 */
  public enum Status {
    RUNNING,
    SUCCESS,
    TIMEOUT,
    BLOCKED
  }

  public enum Recovery {
    OFF,
    TRACKING,
    CHECKING,
    PAUSED,
    RETRYING,
    RESUMED,
    NO_PROGRESS,
    DEADLINE,
    OUTSIDE_CORRIDOR,
    SECOND_STALL;

    boolean blocked() {
      return switch (this) {
        case NO_PROGRESS, DEADLINE, OUTSIDE_CORRIDOR, SECOND_STALL -> true;
        default -> false;
      };
    }
  }

  /** 单周期输出：场地相对速度、参考进度、当前门序号与是否卡住。 */
  public record Result(
      Status status,
      ChassisVelocities fieldRelativeVelocity,
      double phaseSeconds,
      int gateIndex,
      boolean clamped,
      Recovery recovery) {}

  private static final double TIME_EPSILON = 1e-6;

  private final Trajectory<SwerveSample> trajectory;
  private final List<Gate> gates;
  private final Tuning tuning;
  private final double totalTime;
  private final StallRecovery recovery;
  private Recovery stage = Recovery.OFF;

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
    this(trajectory, config, tuning, false);
  }

  public GatedTrajectoryFollower(
      Trajectory<SwerveSample> trajectory,
      GateConfig config,
      Tuning tuning,
      boolean allowRecovery) {
    if (allowRecovery) {
      recovery = new StallRecovery();
      stage = Recovery.TRACKING;
    } else {
      recovery = null;
    }
    this.trajectory = trajectory;
    this.gates = config.buildGates(trajectory);
    this.tuning = tuning;
    totalTime = trajectory.getTotalTime();
  }

  public Result step(double now, Pose2d pose, ChassisVelocities robotRelativeVelocity) {
    if (status != Status.RUNNING) {
      return new Result(status, new ChassisVelocities(), phase, gateIndex, false, stage);
    }
    double dt = 0;
    if (lastNowSet) {
      dt = Math.max(0, now - lastNow);
    }
    lastNowSet = true;
    lastNow = now;

    if (recovery != null) {
      var reference = trajectory.sampleAt(phase, false).orElseThrow();
      var gate = gates.get(gateIndex);
      boolean awayFromGate =
          phase < gate.timeSeconds() - tuning.advanceWindowSeconds()
              && pose.getTranslation().getDistance(gate.pose().getTranslation())
                  > TrajectoryConstants.RECOVERY_GATE_CLEARANCE_METERS;
      stage =
          recovery.update(
              now, dt, pose, robotRelativeVelocity, reference, lastCommand, awayFromGate);
      if (stage.blocked()) status = Status.BLOCKED;
      if (stage == Recovery.PAUSED || stage == Recovery.RETRYING || status == Status.BLOCKED) {
        // 走真实时间但不走轨迹时间，不验门、不扫过暂停前的位置。
        lastPose = pose;
        if (stage == Recovery.RETRYING) {
          var retry = recovery.retryVelocity(reference, pose);
          lastCommand = smooth(retry, true, reference.getPose(), pose, dt);
        } else {
          lastCommand = new ChassisVelocities();
        }
        return new Result(status, lastCommand, phase, gateIndex, false, stage);
      }
    }

    advancePhase(dt);
    var sample = trajectory.sampleAt(phase, false).orElseThrow();
    boolean clampedNow = isClampedAtGate();
    // 卡在 settle 门时才按剩余距离降速（要停车）；pass 门让前馈带车流过，不降速。
    boolean convergingToStop =
        clampedNow && gateIndex < gates.size() && gates.get(gateIndex).kind() == Kind.SETTLE;

    var raw = fieldVelocity(sample, pose);
    var command = smooth(raw, convergingToStop, sample.getPose(), pose, dt);

    updateTimeout(now, clampedNow);
    if (status == Status.RUNNING) {
      validateGate(now, pose, robotRelativeVelocity);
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
    return new Result(status, command, phase, gateIndex, clampedNow, stage);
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
  private ChassisVelocities fieldVelocity(SwerveSample sample, Pose2d pose) {
    double xError = sample.x - pose.getX();
    double yError = sample.y - pose.getY();
    double headingError = sample.getPose().getRotation().minus(pose.getRotation()).getRadians();
    return new ChassisVelocities(
        sample.vx + tuning.kpXy() * xError,
        sample.vy + tuning.kpXy() * yError,
        sample.omega + tuning.kpHeading() * headingError);
  }

  // 限速与限加速度：向 settle 停车点收敛时按剩余距离降速，平移合速度与角速度分别限制本周变化量。
  private ChassisVelocities smooth(
      ChassisVelocities raw, boolean convergingToStop, Pose2d target, Pose2d pose, double dt) {
    double maxSpeed = tuning.maxSpeedMetersPerSecond();
    if (convergingToStop) {
      double remaining = pose.getTranslation().getDistance(target.getTranslation());
      maxSpeed =
          Math.min(maxSpeed, Math.sqrt(2 * tuning.maxAccelMetersPerSecondSquared() * remaining));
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
      double maxDelta = tuning.maxAccelMetersPerSecondSquared() * dt;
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

    return new ChassisVelocities(vx, vy, omega);
  }

  private void validateGate(double now, Pose2d pose, ChassisVelocities velocity) {
    if (gateIndex >= gates.size()) {
      return;
    }
    var gate = gates.get(gateIndex);
    // 只在接近当前门的进度窗口内放行，避免回环路线误判后面的门已通过。
    if (phase < gate.timeSeconds() - tuning.advanceWindowSeconds()) {
      return;
    }
    if (gate.kind() == Kind.PASS) {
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

  private static double pointToSegmentDistance(
      Translation2d point, Translation2d a, Translation2d b) {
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
