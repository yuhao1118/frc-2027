// 过点门控轨迹跟随的自动命令：加载一条 Choreo 轨迹，按 pass/settle 门验收推进。
// 联盟变换由 field 包处理；取消或故障停车，回放走 AdvantageKit 原生。
package frc.robot.commands.drive;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.field.FieldTransforms;
import frc.robot.pathplanning.GatedTrajectoryFollower;
import frc.robot.pathplanning.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tuning;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.HashMap;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;

/** 单条轨迹的过点门控跟随；普通路段按时间跟随，门处验收后才推进参考进度。 */
public final class FollowTrajectory implements Command {
  public enum Result {
    RUNNING,
    SUCCESS,
    TIMEOUT,
    CANCELLED,
    FAULT,
    UNKNOWN_ALLIANCE
  }

  public enum Reason {
    NONE,
    UNKNOWN_ROUTE,
    MISSING_TRAJECTORY,
    EMPTY_TRAJECTORY,
    UNKNOWN_ALLIANCE,
    POSE_UNHEALTHY,
    GATE_TIMEOUT,
    CANCELLED,
    REQUEST_FAILED,
    TUNING_REJECTED,
    DISCONTINUITY
  }

  /** 仅试调命令在启动时取一份参数；普通路线不读试调输入。 */
  public interface Trial {
    Optional<Tuning> take(String route, Tuning defaults);

    void applied(Tuning actual);

    boolean allowed();

    void ended(Result result, Reason reason);
  }

  private final Drive drive;
  private final PoseState poseState;
  private final String name;
  private final Supplier<Optional<Trajectory<SwerveSample>>> trajectorySupplier;
  private final Supplier<Optional<Alliance>> alliance;
  private final boolean resetStart;
  private final DoubleSupplier clock;
  private final Tuning tuning;
  private Trial trial;

  private Trajectory<SwerveSample> trajectory;
  private GatedTrajectoryFollower follower;
  private Result result = Result.RUNNING;
  private Reason reason = Reason.NONE;
  private int passedGates;
  private Pose2d previousEnd;
  private final Map<Integer, Runnable> gateActions = new HashMap<>();
  private boolean registered = true;
  private BooleanSupplier requestFailed = () -> false;

  public FollowTrajectory forTrial(Trial trial) {
    this.trial = Objects.requireNonNull(trial);
    return this;
  }

  /** 续段只核对衔接，不用重置位姿来掩盖偏差。 */
  public FollowTrajectory afterStopAt(Pose2d previousEnd) {
    if (resetStart) {
      throw new IllegalStateException("Continuation cannot reset pose");
    }
    this.previousEnd = Objects.requireNonNull(previousEnd);
    return this;
  }

  public Pose2d endPose() {
    return trajectory.getFinalPose(false).orElseThrow();
  }

  private boolean closeTo(Pose2d start, Pose2d pose) {
    return start.getTranslation().getDistance(pose.getTranslation())
            <= TrajectoryConstants.SETTLE_POSITION_METERS
        && Math.abs(start.getRotation().minus(pose.getRotation()).getRadians())
            <= TrajectoryConstants.SETTLE_ANGLE_RADIANS;
  }

  /** 门从 1 开始，每门一个回调。只在实际通过时执行，重新调度后可再次触发。 */
  public FollowTrajectory onGate(int number, Runnable action) {
    if (number < 1) {
      throw new IllegalArgumentException("Gate numbers start at 1");
    }
    if (gateActions.putIfAbsent(number, Objects.requireNonNull(action)) != null) {
      throw new IllegalArgumentException("Duplicate action for gate " + number);
    }
    return this;
  }

  /** 只读本次请求的失败条件，过门提交后在同一拍复核。 */
  public FollowTrajectory abortWhen(BooleanSupplier requestFailed) {
    this.requestFailed = Objects.requireNonNull(requestFailed);
    return this;
  }

  /** 未登记的名称也通过单段命令停车、记原因，不能把 Hold 当轨迹执行。 */
  public static FollowTrajectory unknownRoute(
      Drive drive, PoseState pose, String name, DoubleSupplier clock) {
    var rejected =
        new FollowTrajectory(drive, pose, name, Optional::empty, Optional::empty, false, clock);
    rejected.registered = false;
    return rejected;
  }

  public FollowTrajectory(
      Drive drive,
      PoseState poseState,
      String name,
      Supplier<Optional<Trajectory<SwerveSample>>> trajectorySupplier,
      Supplier<Optional<Alliance>> alliance,
      boolean resetStart,
      DoubleSupplier clock) {
    this(
        drive,
        poseState,
        name,
        trajectorySupplier,
        alliance,
        resetStart,
        clock,
        TrajectoryConstants.followerTuning());
  }

  public FollowTrajectory(
      Drive drive,
      PoseState poseState,
      String name,
      Supplier<Optional<Trajectory<SwerveSample>>> trajectorySupplier,
      Supplier<Optional<Alliance>> alliance,
      boolean resetStart,
      DoubleSupplier clock,
      Tuning tuning) {
    this.tuning = tuning;
    this.drive = drive;
    this.poseState = poseState;
    this.name = name;
    this.trajectorySupplier = trajectorySupplier;
    this.alliance = alliance;
    this.resetStart = resetStart;
    this.clock = clock;
  }

  @Override
  public void run(Coroutine coroutine) {
    result = Result.RUNNING;
    reason = Reason.NONE;
    passedGates = 0;
    Logger.recordOutput("Auto/Name", name);
    Logger.recordOutput("Auto/SpeedLimit", tuning.maxSpeedMetersPerSecond());
    Logger.recordOutput("Auto/AccelerationLimit", tuning.maxAccelMetersPerSecondSquared());
    Logger.recordOutput("Auto/Phase", 0.0);
    Logger.recordOutput("Auto/ReferenceSpeedMps", 0.);
    Logger.recordOutput("Auto/GateIndex", 0);
    logResult();
    follower = null;
    trajectory = null;
    Tuning actual = tuning;
    if (trial != null) {
      var selected = trial.take(name, tuning);
      if (selected.isEmpty()) {
        finish(Result.FAULT, Reason.TUNING_REJECTED);
        return;
      }
      actual = selected.get();
    }
    if (!loadTrajectory(actual)) {
      return;
    }
    while (true) {
      step();
      if (result != Result.RUNNING) {
        return;
      }
      coroutine.yield();
    }
  }

  /** 按已知联盟装载并变换轨迹；联盟未知或轨迹缺失时直接以对应结果结束。 */
  private boolean loadTrajectory(Tuning actual) {
    if (!registered) {
      finish(Result.FAULT, Reason.UNKNOWN_ROUTE);
      return false;
    }
    var known = alliance.get();
    if (known.isEmpty()) {
      finish(Result.UNKNOWN_ALLIANCE, Reason.UNKNOWN_ALLIANCE);
      return false;
    }
    var loaded = trajectorySupplier.get().orElse(null);
    if (loaded == null) {
      finish(Result.FAULT, Reason.MISSING_TRAJECTORY);
      return false;
    }
    if (loaded.samples().isEmpty()) {
      finish(Result.FAULT, Reason.EMPTY_TRAJECTORY);
      return false;
    }
    if (!poseState.healthy()) {
      finish(Result.FAULT, Reason.POSE_UNHEALTHY);
      return false;
    }
    trajectory = FieldTransforms.forAlliance(loaded, known.get() == Alliance.RED);
    var start = trajectory.getInitialPose(false).orElseThrow();
    if (previousEnd != null
        && (!closeTo(start, previousEnd) || !closeTo(start, poseState.getPose()))) {
      finish(Result.FAULT, Reason.DISCONTINUITY);
      return false;
    }
    follower = new GatedTrajectoryFollower(trajectory, TrajectoryConstants.gateConfig(), actual);
    if (trial != null) trial.applied(actual);
    if (resetStart) {
      drive.resetPose(start);
    }
    Logger.recordOutput("Auto/TrajectoryName", trajectory.name());
    Logger.recordOutput("Auto/Trajectory", trajectory.getPoses());
    return true;
  }

  private void step() {
    if (!poseState.healthy()) {
      finish(Result.FAULT, Reason.POSE_UNHEALTHY);
      return;
    }
    if (trial != null && !trial.allowed()) {
      finish(Result.CANCELLED, Reason.CANCELLED);
      return;
    }
    if (requestFailed.getAsBoolean()) {
      finish(Result.FAULT, Reason.REQUEST_FAILED);
      return;
    }
    var res = follower.step(clock.getAsDouble(), poseState.getPose(), poseState.getVelocity());

    Logger.recordOutput("Auto/Phase", res.phaseSeconds());
    Logger.recordOutput("Auto/GateIndex", res.gateIndex());
    Logger.recordOutput("Auto/Clamped", res.clamped());
    Logger.recordOutput("Auto/Status", res.status().name());
    Logger.recordOutput("Auto/TargetPose", res.target());
    Logger.recordOutput("Auto/ReferenceSpeedMps", res.referenceSpeedMps());
    if (res.status() == Status.TIMEOUT) {
      finish(Result.TIMEOUT, Reason.GATE_TIMEOUT);
      return;
    }
    if (res.gateIndex() > passedGates) {
      passedGates = res.gateIndex();
      var action = gateActions.get(passedGates);
      if (action != null) {
        action.run();
        if (requestFailed.getAsBoolean()) {
          finish(Result.FAULT, Reason.REQUEST_FAILED);
          return;
        }
      }
    }
    if (res.status() == Status.SUCCESS) {
      finish(Result.SUCCESS, Reason.NONE);
    } else {
      drive.runVelocity(res.fieldRelativeVelocity().toRobotRelative(poseState.getRotation()));
    }
  }

  private void finish(Result value, Reason cause) {
    reason = cause;
    result = value;
    drive.stop();
    logResult();
    if (trial != null && cause != Reason.TUNING_REJECTED) trial.ended(result, reason);
  }

  @Override
  public void onExit() {
    Logger.recordOutput("Auto/ReferenceSpeedMps", 0.);
  }

  // 外部取消会直接退出协程，跳过 finish。
  @Override
  public void onCancel() {
    drive.stop();
    if (result == Result.RUNNING) {
      result = Result.CANCELLED;
      reason = Reason.CANCELLED;
      if (trial != null && follower != null) trial.ended(result, reason);
    }
    logResult();
  }

  private void logResult() {
    Logger.recordOutput("Auto/Result", result.name());
    Logger.recordOutput("Auto/Reason", reason.name());
  }

  public Reason reason() {
    return reason;
  }

  public Result result() {
    return result;
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "FollowTrajectory";
  }
}
