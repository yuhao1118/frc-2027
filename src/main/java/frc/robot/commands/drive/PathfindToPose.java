// 从实测起步。整条任务持有 Drive，每段只在停车放行后接续。
// 失败写原因并返回。正常结束或中断都由 onExit 停车。
package frc.robot.commands.drive;

import frc.robot.PathfindingAssembly;
import frc.robot.commands.drive.DriveCommands.Result;
import frc.robot.controls.DriverControls;
import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.GateActions;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import frc.robot.pathplanning.planner.RoutePlanner;
import frc.robot.pathplanning.planner.RoutePlanner.Ready;
import frc.robot.pathplanning.planner.RoutePlanner.Signal;
import frc.robot.pathplanning.planner.TrajectorySegment;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class PathfindToPose implements Command {
  private static final double PLAN_WAIT_SECONDS = 1;

  // 外层按停车门严格递增。三个内层循环都经 awaitNextCycle 让出并在恢复后重验。
  // WPILib 的循环检查只识别直接写在循环体中的 yield。
  @Override
  @SuppressWarnings("WPILib.CoroutineYieldInLoop")
  public void run(Coroutine coroutine) {
    if (!startFromMeasurement()) {
      return;
    }

    // 0 表示刚出发。普通门在跟随途中交付动作，只有停车门放行后才从实测位置重新规划。
    int stoppedAt = 0;

    while (stoppedAt < goal.lastGateNumber()) {
      var route = awaitRoute(coroutine, stoppedAt);

      if (route.isEmpty()) {
        return;
      }

      var segment = route.get();

      if (!followSegment(coroutine, segment)) {
        return;
      }

      if (!holdAtStop(coroutine, segment.stopNumber())) {
        return;
      }

      stoppedAt = segment.stopNumber();
    }

    finish(Result.SUCCESS, Reason.NONE);
  }

  @SuppressWarnings("WPILib.CoroutineYieldInLoop")
  private boolean followSegment(Coroutine coroutine, TrajectorySegment segment) {
    var follower = new GatedTrajectoryFollower(segment, planner.config(), feedback);

    while (true) {
      var step = follower.step(now, pose, measured);

      if (!checks.isFinite(step)) {
        return fail(Reason.INVALID_STATE);
      }

      log.recordReference(step, follower.feedback());

      if (!checks.advanceReference(pose, step)) {
        return fail(Reason.BLOCKED_MOTION);
      }
      if (checks.offTrack(step)) {
        return fail(Reason.TRACKING_ERROR);
      }
      if (step.status() == Status.TIMEOUT) {
        return fail(Reason.GATE_TIMEOUT);
      }

      // 先交付末门动作，动作失败时不能把这一段判为成功。
      if (step.gatePassed() && !deliverGate(segment, step.gateNumber())) {
        return false;
      }
      if (step.status() == Status.SUCCESS) {
        return true;
      }

      log.recordFollowing(step.clamped());
      drive.runVelocity(step.fieldRelativeVelocity().toRobotRelative(pose.getRotation()));

      if (!awaitNextCycle(coroutine)) {
        return false;
      }
    }
  }

  private boolean deliverGate(TrajectorySegment segment, int number) {
    if (!goal.requiresWaypoints()) {
      return true;
    }

    var crossing = measured.toFieldRelative(pose.getRotation());

    if (number != segment.stopNumber() && !segment.crossingGateForward(goal, number, crossing)) {
      return fail(Reason.WRONG_DIRECTION);
    }

    var action = actions.actionAt(number);
    log.recordGate(number, action != null);

    if (action == null) {
      return true;
    }

    action.run();

    if (actions.hasFailed()) {
      return fail(Reason.ACTION_FAILED);
    }

    return true;
  }

  @SuppressWarnings("WPILib.CoroutineYieldInLoop")
  private boolean holdAtStop(Coroutine coroutine, int number) {
    if (!goal.requiresWaypoints()) {
      return true;
    }

    while (true) {
      drive.stop();

      if (actions.canRelease(number)) {
        return true;
      }

      log.recordWaitingForAction();

      if (!awaitNextCycle(coroutine)) {
        return false;
      }

      // 抵达当拍已由跟随器确认停稳，等动作跨拍后才需要复查。
      if (!checks.atStop(number, pose, measured)) {
        return fail(Reason.TRACKING_ERROR);
      }
    }
  }

  @Override
  public void onExit() {
    log.clearReferenceSpeed();
    drive.stop();
    planner.cancel();

    if (result != Result.SUCCESS) {
      actions.withdraw();
    }

    if (controls != null && (controls.pathfindHeld() || controls.alignmentHeld())) {
      controls.suppressAssist();
    }
  }

  @Override
  public void onCancel() {
    if (result == Result.RUNNING) {
      finish(Result.CANCELLED, cancellationReason());
    }
  }

  private Optional<TrajectorySegment> awaitRoute(Coroutine coroutine, int passed) {
    double submitted = now;

    if (passed > 0) {
      checks.resetReference(pose);
      log.clearReferenceSpeed();
    }

    var submission = planner.start(goal, passed, pose);

    if (passed == 0) {
      log.recordSubmission(planner.requestId());
    }

    if (submission instanceof Ready(var segment)) {
      log.recordSegment(segment);

      // 近点当拍建好，沿用启动时的实测。只有让出协程后才会有新一拍。
      log.beginStep();

      if (actions.hasFailed()) {
        return rejected(Reason.ACTION_FAILED);
      }

      return Optional.of(segment);
    }

    // 续段已经在 holdAtStop 停车。首次异步提交还没开始计 StepMs。
    if (passed == 0) {
      drive.stop();
    }

    log.recordWaitingForRoute();
    return awaitCandidate(coroutine, submitted);
  }

  @SuppressWarnings("WPILib.CoroutineYieldInLoop")
  private Optional<TrajectorySegment> awaitCandidate(Coroutine coroutine, double submitted) {
    while (awaitNextCycle(coroutine)) {
      log.recordWaitSeconds(now - submitted);

      if (now - submitted >= PLAN_WAIT_SECONDS) {
        return rejected(Reason.PLAN_TIMEOUT);
      }

      switch (planner.poll(pose, measured)) {
        case Signal.SEARCH_ERROR -> {
          return rejected(Reason.SEARCH_ERROR);
        }
        case Signal.INVALID_TASK -> {
          return rejected(Reason.INVALID_TASK);
        }
        case Signal.WAITING -> drive.stop();
        case Ready(var next) -> {
          if (!checks.fitsBudget(next, now - started)) {
            return rejected(Reason.TOTAL_TIMEOUT);
          }

          log.recordSegment(next);

          // 组合轮速预检和首次跟随分两拍。
          if (!next.multiTurn()) {
            return Optional.of(next);
          }

          drive.stop();

          if (!awaitNextCycle(coroutine)) {
            return Optional.empty();
          }

          return Optional.of(next);
        }
      }
    }

    return Optional.empty();
  }

  private boolean startFromMeasurement() {
    log.beginRun(RobotState.getRobotMode().name());
    result = Result.RUNNING;
    reason = Reason.NONE;
    started = clock.getAsDouble();
    now = started;

    pose = state.getPose();
    measured = state.getVelocity();
    var side = alliance.get();
    checks.resetForRun(pose);

    var issue = startIssue(pose, measured, side);

    // 整趟只在启动时读取一次增益。停车后即使重建轨迹，下一段也沿用这次的值。
    var gains = readFeedback.get();

    if (issue == Reason.NONE && gains.isEmpty()) {
      issue = Reason.INVALID_FEEDBACK;
    }

    log.recordStart(pose, planner.requestId(), side, issue.name(), issue == Reason.NONE);

    if (issue != Reason.NONE) {
      return fail(issue);
    }

    feedback = gains.orElseThrow();
    return true;
  }

  // 等路、跟随和等动作都从这里进入下一拍。等待也占用整趟时间，恢复后先复查车况。
  private boolean awaitNextCycle(Coroutine coroutine) {
    log.endStep();
    coroutine.yield();

    log.beginStep();
    pose = state.getPose();
    now = clock.getAsDouble();
    measured = state.getVelocity();

    var issue = ongoingIssue(pose, measured, alliance.get());

    if (issue != Reason.NONE) {
      return fail(issue);
    }
    if (now - started >= planner.config().budgetSeconds()) {
      return fail(Reason.TOTAL_TIMEOUT);
    }
    if (!checks.advanceMotion(pose)) {
      return fail(Reason.BLOCKED_MOTION);
    }
    if (actions.hasFailed()) {
      return fail(Reason.ACTION_FAILED);
    }

    return true;
  }

  private Reason startIssue(Pose2d current, ChassisVelocities speed, Optional<Alliance> side) {
    var issue = ongoingIssue(current, speed, side);

    if (issue != Reason.NONE) {
      return issue;
    }
    if (!checks.isStationary(speed)) {
      return Reason.MOVING;
    }
    if (!validGoal) {
      return Reason.INVALID_TASK;
    }
    if (!checks.startClear(current)) {
      return Reason.BLOCKED_START;
    }
    if (!checks.shortSegmentClear(current)) {
      return Reason.BLOCKED_SHORT_SEGMENT;
    }

    return Reason.NONE;
  }

  private Reason ongoingIssue(Pose2d current, ChassisVelocities speed, Optional<Alliance> side) {
    if (controls != null && controls.manualOverride()) {
      return Reason.MANUAL_OVERRIDE;
    }
    if (RobotState.isUtility() && (RobotState.isFMSAttached() || RobotState.isEStopped())) {
      return Reason.STATION_UNSAFE;
    }
    if (side.isEmpty()) {
      return Reason.UNKNOWN_ALLIANCE;
    }
    if (side.get() != Alliance.BLUE) {
      return Reason.RED_ALLIANCE;
    }
    if (!planner.map().ready()) {
      return Reason.MAP_UNAVAILABLE;
    }
    if (!state.precise()) {
      return Reason.POSE_NOT_PRECISE;
    }
    if (!checks.isFinite(current, speed)) {
      return Reason.INVALID_STATE;
    }

    return Reason.NONE;
  }

  private Reason cancellationReason() {
    if (!RobotState.isEnabled()) {
      return Reason.DISABLED;
    }
    if (controls == null) {
      return Reason.INTERRUPTED;
    }
    if (!controls.connected()) {
      return Reason.DISCONNECTED;
    }
    if (controls.xLock()) {
      return Reason.LOCKED;
    }
    if (controls.alignmentHeld()) {
      return Reason.ASSIST_CONFLICT;
    }
    if (!controls.pathfindHeld()) {
      return Reason.RELEASED;
    }

    return Reason.INTERRUPTED;
  }

  private Optional<TrajectorySegment> rejected(Reason issue) {
    fail(issue);
    return Optional.empty();
  }

  private boolean fail(Reason issue) {
    var status =
        switch (issue) {
          case PLAN_TIMEOUT, TOTAL_TIMEOUT, GATE_TIMEOUT -> Result.TIMEOUT;
          case MANUAL_OVERRIDE -> Result.MANUAL_OVERRIDE;
          default -> Result.FAULT;
        };

    finish(status, issue);
    return false;
  }

  private void finish(Result value, Reason cause) {
    result = value;
    reason = cause;
    log.recordExit(result.name(), reason.name());
  }

  public enum Reason {
    NONE,
    UNKNOWN_ALLIANCE,
    RED_ALLIANCE,
    MAP_UNAVAILABLE,
    POSE_NOT_PRECISE,
    INVALID_STATE,
    MOVING,
    INVALID_TASK,
    INVALID_FEEDBACK,
    STATION_UNSAFE,
    ACTION_FAILED,
    WRONG_DIRECTION,
    BLOCKED_START,
    BLOCKED_SHORT_SEGMENT,
    SEARCH_ERROR,
    PLAN_TIMEOUT,
    TOTAL_TIMEOUT,
    GATE_TIMEOUT,
    BLOCKED_MOTION,
    TRACKING_ERROR,
    MANUAL_OVERRIDE,
    DISABLED,
    RELEASED,
    DISCONNECTED,
    LOCKED,
    ASSIST_CONFLICT,
    INTERRUPTED
  }

  private final Supplier<Optional<Gains>> readFeedback;
  private Gains feedback;

  private final Drive drive;
  private final PoseState state;
  private final Supplier<Optional<Alliance>> alliance;
  private final DoubleSupplier clock;

  private final MotionChecks checks;
  private final ExecutionLog log;
  private final RoutePlanner planner;
  private final DriverControls controls;
  private final RouteGoal goal;
  private final boolean validGoal;
  private final GateActions actions;

  private Result result;
  private Reason reason;
  private double started;
  private Pose2d pose;
  private ChassisVelocities measured;
  private double now;

  public PathfindToPose(PathfindingAssembly assembly, RouteGoal goal) {
    this(assembly, goal, (DriverControls) null);
  }

  public PathfindToPose(PathfindingAssembly assembly, RouteGoal goal, DriverControls controls) {
    this(assembly, goal, controls, () -> Optional.of(assembly.planner().config().gains()));
  }

  public PathfindToPose(
      PathfindingAssembly assembly, RouteGoal goal, Supplier<Optional<Gains>> readFeedback) {
    this(assembly, goal, null, readFeedback);
  }

  private PathfindToPose(
      PathfindingAssembly assembly,
      RouteGoal goal,
      DriverControls controls,
      Supplier<Optional<Gains>> readFeedback) {
    this.readFeedback = readFeedback;
    drive = assembly.drive();
    state = assembly.poseState();
    alliance = assembly.alliance();
    clock = assembly.clock();
    planner = assembly.planner();
    this.goal = goal;

    // 任务和地图在装配时已固定。预览和启动只需复用这次核对的结果。
    validGoal = goal.validFor(planner.map());
    this.controls = controls;

    checks = new MotionChecks(goal, planner.map(), planner.config().budgetSeconds());
    actions = new GateActions(goal);
    log = new ExecutionLog(goal, planner.config(), planner.map(), controls == null);
  }

  public boolean preview() {
    var current = state.getPose();
    var side = alliance.get();
    var issue = startIssue(current, state.getVelocity(), side);

    log.recordPreview(current, planner.requestId(), side, issue.name(), issue == Reason.NONE);
    return issue == Reason.NONE;
  }

  public void clearPreview() {
    log.clearPreview();
  }

  public GateActions actions() {
    return actions;
  }

  public Result result() {
    return result;
  }

  public Reason reason() {
    return reason;
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "PathfindToPose";
  }
}
