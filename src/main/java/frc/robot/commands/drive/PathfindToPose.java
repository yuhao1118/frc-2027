// 蓝方自动与按住 Back 共用的 v3 底盘命令。按实测位置起步，在通过指定门后交付动作。
// 等路、跟随、终点纠偏都有时限。失败和取消交还底盘，不重置定位，不直线兜底。
package frc.robot.commands.drive;

import frc.robot.commands.drive.DriveCommands.Motion;
import frc.robot.commands.drive.DriveCommands.Result;
import frc.robot.controls.DriverControls;
import frc.robot.field.FieldAssembly.Grid;
import frc.robot.pathplanning.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.RoutePlanner;
import frc.robot.pathplanning.RoutePlanner.Plan;
import frc.robot.pathplanning.RoutePlanner.Request;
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
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class PathfindToPose implements Command, Motion<Double, Plan> {
  public static final String AUTO_NAME = "practice-pathfind";
  private static final double WAIT_SECONDS = 1;
  private static final double TOTAL_SECONDS = 14;
  private static final double NEARBY_METERS = .40;
  private static final double MAX_ERROR_METERS = .25;

  public enum Reason {
    NONE,
    UNKNOWN_ALLIANCE,
    RED_ALLIANCE,
    MAP_UNAVAILABLE,
    POSE_NOT_PRECISE,
    INVALID_STATE,
    MOVING,
    INVALID_TASK,
    ACTION_FAILED,
    WRONG_DIRECTION,
    BLOCKED_START,
    BLOCKED_SHORT_SEGMENT,
    SEARCH_ERROR,
    PLAN_TIMEOUT,
    TOTAL_TIMEOUT,
    GATE_TIMEOUT,
    BLOCKED_MOTION,
    INSUFFICIENT_BRAKING_SPACE,
    TRACKING_ERROR,
    MANUAL_OVERRIDE,
    DISABLED,
    RELEASED,
    DISCONNECTED,
    LOCKED,
    ASSIST_CONFLICT,
    INTERRUPTED
  }

  private final Drive drive;
  private final PoseState state;
  private final Supplier<Optional<Alliance>> alliance;
  private final DoubleSupplier clock;
  private final RoutePlanner planner;
  private final Grid map;
  private final DriverControls controls;
  private Result result;
  private Reason reason;
  private double started;
  private Translation2d previous;
  private Translation2d previousTarget;
  private Plan plan;
  private boolean previewing;
  private final Request task;
  private final Map<Integer, Runnable> actions = new HashMap<>();
  private final Map<Integer, BooleanSupplier> ready = new HashMap<>();
  private BooleanSupplier actionFailed = () -> false;
  private Runnable withdraw = () -> {};
  private int offset;
  private int passed;
  private boolean waitingAction;
  private double planningSince;

  private Pose2d goal() {
    if (task == null) return map.goal();
    return task.goal();
  }

  /** 门编号从 1 开始。仅 settle 允许等待，等待占用总时限。 */
  public PathfindToPose onGate(Request reviewed, int gate, Runnable action) {
    // 绑定必须对应已审阅的完整点序和约束，不能只看同名文件或点数。
    if (!Objects.equals(task, reviewed)) throw new IllegalArgumentException("changed route");
    if (task == null
        || gate < 1
        || gate > task.points().size()
        || actions.putIfAbsent(gate, Objects.requireNonNull(action)) != null)
      throw new IllegalArgumentException("gate " + gate);
    return this;
  }

  public PathfindToPose waitAt(Request reviewed, int gate, BooleanSupplier qualified) {
    if (!Objects.equals(task, reviewed)) throw new IllegalArgumentException("changed route");
    if (task == null
        || gate < 1
        || gate > task.points().size()
        || !task.points().get(gate - 1).stop()) throw new IllegalArgumentException("stop " + gate);
    if (ready.putIfAbsent(gate, Objects.requireNonNull(qualified)) != null)
      throw new IllegalArgumentException("duplicate wait " + gate);
    return this;
  }

  public PathfindToPose monitor(BooleanSupplier failed, Runnable withdrawPending) {
    actionFailed = Objects.requireNonNull(failed);
    withdraw = Objects.requireNonNull(withdrawPending);
    return this;
  }

  public PathfindToPose(
      Drive drive,
      PoseState state,
      Supplier<Optional<Alliance>> alliance,
      DoubleSupplier clock,
      RoutePlanner planner) {
    this(drive, state, alliance, clock, planner, null);
  }

  public PathfindToPose(
      Drive drive,
      PoseState state,
      Supplier<Optional<Alliance>> alliance,
      DoubleSupplier clock,
      RoutePlanner planner,
      DriverControls controls) {
    this(drive, state, alliance, clock, planner, controls, null);
  }

  public PathfindToPose(
      Drive drive,
      PoseState state,
      Supplier<Optional<Alliance>> alliance,
      DoubleSupplier clock,
      RoutePlanner planner,
      DriverControls controls,
      Request task) {
    this.task = task;
    this.drive = drive;
    this.state = state;
    this.alliance = alliance;
    this.clock = clock;
    this.planner = planner;
    map = planner.map();
    this.controls = controls;
  }

  public Reason readiness() {
    var problem = ongoingIssue();
    if (problem != Reason.NONE) return problem;
    var speed = state.getVelocity();
    if (Math.hypot(speed.vx, speed.vy) > TrajectoryConstants.SETTLE_SPEED_METERS_PER_SECOND
        || Math.abs(speed.omega) > TrajectoryConstants.SETTLE_OMEGA_RADIANS_PER_SECOND) {
      return Reason.MOVING;
    }
    var start = state.getPose().getTranslation();
    if (task != null && !planner.ready(task)) return Reason.INVALID_TASK;
    if (!planner.canTraverse(task, start, start)) return Reason.BLOCKED_START;
    var goal = goal().getTranslation();
    if (task == null
        && start.getDistance(goal) <= NEARBY_METERS
        && !planner.canTraverse(task, start, goal)) {
      return Reason.BLOCKED_SHORT_SEGMENT;
    }
    return Reason.NONE;
  }

  private Reason ongoingIssue() {
    if (controls != null && controls.manualOverride()) return Reason.MANUAL_OVERRIDE;
    var side = alliance.get();
    if (side.isEmpty()) return Reason.UNKNOWN_ALLIANCE;
    if (side.get() != Alliance.BLUE) return Reason.RED_ALLIANCE;
    if (!map.ready()) return Reason.MAP_UNAVAILABLE;
    if (!state.precise()) return Reason.POSE_NOT_PRECISE;
    if (!finite(state.getPose(), state.getVelocity())) return Reason.INVALID_STATE;
    return Reason.NONE;
  }

  private static boolean finite(Pose2d pose, ChassisVelocities speed) {
    return Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians())
        && Double.isFinite(speed.vx)
        && Double.isFinite(speed.vy)
        && Double.isFinite(speed.omega);
  }

  private void logTask() {
    if (task == null) {
      Logger.recordOutput("Pathfinding/Waypoints", new Pose2d[0]);
      Logger.recordOutput("Pathfinding/Requirements", new String[0]);
      return;
    }
    Logger.recordOutput(
        "Pathfinding/Waypoints",
        task.points().stream().map(point -> point.pose()).toArray(Pose2d[]::new));
    Logger.recordOutput(
        "Pathfinding/Requirements",
        task.points().stream().map(Object::toString).toArray(String[]::new));
  }

  public void preview() {
    if (!previewing) {
      logTask();
      Logger.recordOutput("Pathfinding/Trajectory", new Pose2d[0]);
      Logger.recordOutput("Pathfinding/TargetPose", goal());
    }
    previewing = true;
    Logger.recordOutput("Pathfinding/Stage", "PREVIEW");
    Logger.recordOutput("Pathfinding/PreviewPose", state.getPose());
    logReadiness(readiness());
    resetAuto();
  }

  public void clearPreview() {
    if (!previewing) return;
    previewing = false;
    Logger.recordOutput("Pathfinding/Stage", "INACTIVE");
    Logger.recordOutput("Pathfinding/Ready", false);
    Logger.recordOutput("Pathfinding/ReadyReason", "");
    Logger.recordOutput("Pathfinding/TargetPose", Pose2d.ZERO);
    Logger.recordOutput("Auto/Name", "");
    Logger.recordOutput("Auto/TargetPose", Pose2d.ZERO);
  }

  private void logReadiness(Reason problem) {
    Logger.recordOutput("Pathfinding/MapReady", map.ready());
    Logger.recordOutput("Pathfinding/GoalPose", goal());
    Logger.recordOutput("Pathfinding/Ready", problem == Reason.NONE);
    Logger.recordOutput("Pathfinding/ReadyReason", problem.name());
    Logger.recordOutput("Pathfinding/RequestId", planner.requestId());
  }

  private void resetAuto() {
    String name = AUTO_NAME;
    if (task != null) name = task.name();
    Logger.recordOutput("Auto/Name", name);
    Logger.recordOutput("Auto/Trajectory", new Pose2d[0]);
    Logger.recordOutput("Auto/TrajectoryName", "");
    Logger.recordOutput("Auto/Duration", 0.);
    Logger.recordOutput("Auto/Gates", 0);
    Logger.recordOutput("Auto/PreviewRejected", "");
    Logger.recordOutput("Auto/PreviewReason", "");
    Logger.recordOutput("Auto/RedRejected", alliance.get().orElse(null) == Alliance.RED);
    Logger.recordOutput("Auto/TargetPose", goal());
    Logger.recordOutput("Auto/Phase", 0.);
    Logger.recordOutput("Auto/GateIndex", 0);
    Logger.recordOutput("Auto/Clamped", false);
    Logger.recordOutput("Auto/Status", "");
    Logger.recordOutput("Auto/SpeedLimit", planner.limits().maxVelocityMPS());
    Logger.recordOutput("Auto/AccelerationLimit", planner.limits().maxAccelerationMPSSq());
  }

  @Override
  public void run(Coroutine coroutine) {
    long begin = System.nanoTime();
    previewing = false;
    logTask();
    plan = null;
    result = Result.RUNNING;
    reason = Reason.NONE;
    started = clock.getAsDouble();
    planningSince = started;
    waitingAction = false;
    offset = 0;
    passed = 0;
    Logger.recordOutput("Pathfinding/Passed", 0);
    Logger.recordOutput("Pathfinding/ActionGate", 0);
    Logger.recordOutput("Pathfinding/Interval", 0);
    var pose = state.getPose();
    previous = pose.getTranslation();
    previousTarget = previous;
    var problem = readiness();
    logReadiness(problem);
    logStart(pose);
    if (problem != Reason.NONE) {
      reject(problem);
      return;
    }
    boolean nearby = task == null && previous.getDistance(goal().getTranslation()) <= NEARBY_METERS;
    if (task == null) planner.planToGoal(previous, nearby);
    else planner.planRoute(task, 0, previous);
    Logger.recordOutput("Pathfinding/SubmitMs", (System.nanoTime() - begin) / 1e6);
    Logger.recordOutput("Pathfinding/RequestId", planner.requestId());
    if (nearby) {
      follow(Plan.settle(pose, goal(), planner.limits()));
    } else {
      drive.stop();
      Logger.recordOutput("Pathfinding/Stage", "WAITING");
      coroutine.yield();
    }
    while (result == Result.RUNNING) {
      long before = System.nanoTime();
      DriveCommands.applyMotion(drive, state, this);
      Logger.recordOutput("Pathfinding/StepMs", (System.nanoTime() - before) / 1e6);
      if (result == Result.RUNNING) coroutine.yield();
    }
  }

  @Override
  public Optional<Double> readInput(Pose2d pose) {
    double now = clock.getAsDouble();
    var problem = ongoingIssue();
    if (problem != Reason.NONE) {
      reject(problem);
      return Optional.empty();
    }
    double elapsed = now - started;
    if (elapsed >= TOTAL_SECONDS) {
      finish(Result.TIMEOUT, Reason.TOTAL_TIMEOUT);
      return Optional.empty();
    }
    var position = pose.getTranslation();
    if (!planner.canTraverse(task, previous, position)) {
      finish(Result.FAULT, Reason.BLOCKED_MOTION);
      return Optional.empty();
    }
    if (map.shortCourse()
        && !planner.canBrake(position, state.getVelocity().toFieldRelative(pose.getRotation()))) {
      finish(Result.FAULT, Reason.INSUFFICIENT_BRAKING_SPACE);
      return Optional.empty();
    }
    previous = position;
    if (actionFailed.getAsBoolean()) {
      finish(Result.FAULT, Reason.ACTION_FAILED);
      return Optional.empty();
    }
    return Optional.of(now);
  }

  @Override
  public Optional<Plan> resolveTarget(Pose2d pose, Double now) {
    if (waitingAction) {
      stoppedAtGate(now, pose);
      return Optional.empty();
    }
    if (plan != null) return Optional.of(plan);

    Logger.recordOutput("Pathfinding/WaitSeconds", now - planningSince);
    if (now - planningSince >= WAIT_SECONDS) {
      finish(Result.TIMEOUT, Reason.PLAN_TIMEOUT);
      return Optional.empty();
    }
    if (planner.failed()) {
      finish(Result.FAULT, Reason.SEARCH_ERROR);
      return Optional.empty();
    }

    var candidate = planner.tryBuildPlan(pose, state.getVelocity());
    Logger.recordOutput("Pathfinding/RejectReason", planner.rejected());
    if (planner.invalidSection()) {
      finish(Result.FAULT, Reason.INVALID_TASK);
      return Optional.empty();
    }
    if (candidate.isEmpty()) {
      drive.stop();
      return Optional.empty();
    }
    if (task != null && now - started + candidate.get().duration() > TOTAL_SECONDS) {
      finish(Result.TIMEOUT, Reason.TOTAL_TIMEOUT);
      return Optional.empty();
    }
    follow(candidate.get());
    return candidate;
  }

  @Override
  public Optional<ChassisVelocities> solveVelocity(Pose2d pose, Double now, Plan activePlan) {
    var position = pose.getTranslation();
    var output = activePlan.follower().step(now, pose, state.getVelocity());
    if (!finite(output.target(), output.fieldRelativeVelocity())) {
      finish(Result.FAULT, Reason.INVALID_STATE);
      return Optional.empty();
    }
    var target = output.target().getTranslation();
    double error = activePlan.trackingError(position, target);
    Logger.recordOutput("Pathfinding/TargetPose", output.target());
    Logger.recordOutput("Pathfinding/ReferenceSpeedMps", output.referenceSpeedMps());
    Logger.recordOutput("Pathfinding/ErrorMeters", error);
    if (controls == null) {
      Logger.recordOutput("Auto/Phase", output.phaseSeconds());
      Logger.recordOutput("Auto/GateIndex", offset + output.gateIndex());
      Logger.recordOutput("Auto/Clamped", output.clamped());
      Logger.recordOutput("Auto/Status", output.status().name());
      Logger.recordOutput("Auto/TargetPose", output.target());
    }

    if (!planner.canTraverse(task, position, target)
        || !planner.canTraverse(task, previousTarget, target)) {
      finish(Result.FAULT, Reason.BLOCKED_MOTION);
      return Optional.empty();
    }
    if (!planner.canBrake(position, output.fieldRelativeVelocity())) {
      finish(Result.FAULT, Reason.INSUFFICIENT_BRAKING_SPACE);
      return Optional.empty();
    }
    previousTarget = target;
    if (error > MAX_ERROR_METERS) {
      finish(Result.FAULT, Reason.TRACKING_ERROR);
      return Optional.empty();
    }
    if (output.status() == Status.TIMEOUT) {
      finish(Result.TIMEOUT, Reason.GATE_TIMEOUT);
      return Optional.empty();
    }
    if (task != null && offset + output.gateIndex() > passed) {
      if (!passGate(now, pose)) return Optional.empty();
    }
    if (output.status() == Status.SUCCESS) {
      finish(Result.SUCCESS, Reason.NONE);
      return Optional.empty();
    }

    String stage = "FOLLOWING";
    if (output.clamped()) stage = "SETTLING";
    Logger.recordOutput("Pathfinding/Stage", stage);
    return Optional.of(output.fieldRelativeVelocity());
  }

  private boolean passGate(double now, Pose2d pose) {
    var point = task.points().get(passed);
    if (!point.stop()
        && !planner.advancing(
            task, passed, state.getVelocity().toFieldRelative(pose.getRotation()))) {
      finish(Result.FAULT, Reason.WRONG_DIRECTION);
      return false;
    }
    passed++;
    Logger.recordOutput("Pathfinding/Passed", passed);
    var action = actions.get(passed);
    if (action != null) {
      Logger.recordOutput("Pathfinding/ActionGate", passed);
      action.run();
    }
    if (actionFailed.getAsBoolean()) {
      finish(Result.FAULT, Reason.ACTION_FAILED);
      return false;
    }
    if (point.stop()) {
      waitingAction = true;
      stoppedAtGate(now, pose);
      // 即使动作当拍就绪，也要等下一拍才能跟随余段。
      return false;
    }
    return true;
  }

  private void stoppedAtGate(double now, Pose2d pose) {
    drive.stop();
    var stop = task.points().get(passed - 1).pose();
    var speed = state.getVelocity();
    if (stop.getTranslation().getDistance(pose.getTranslation())
            > TrajectoryConstants.SETTLE_POSITION_METERS
        || Math.abs(stop.getRotation().minus(pose.getRotation()).getRadians())
            > TrajectoryConstants.SETTLE_ANGLE_RADIANS
        || Math.hypot(speed.vx, speed.vy) > TrajectoryConstants.SETTLE_SPEED_METERS_PER_SECOND
        || Math.abs(speed.omega) > TrajectoryConstants.SETTLE_OMEGA_RADIANS_PER_SECOND) {
      finish(Result.FAULT, Reason.TRACKING_ERROR);
      return;
    }
    var qualified = ready.get(passed);
    if (qualified != null && !qualified.getAsBoolean()) {
      Logger.recordOutput("Pathfinding/Stage", "WAITING_ACTION");
      return;
    }
    waitingAction = false;
    if (passed == task.points().size()) {
      finish(Result.SUCCESS, Reason.NONE);
      return;
    }
    offset = passed;
    planningSince = now;
    plan = null;
    previousTarget = pose.getTranslation();
    Logger.recordOutput("Pathfinding/ReferenceSpeedMps", 0.);
    planner.planRoute(task, offset, previousTarget);
    Logger.recordOutput("Pathfinding/Stage", "WAITING");
  }

  private void follow(Plan accepted) {
    plan = accepted;
    Logger.recordOutput("Pathfinding/Trajectory", plan.poses());
    if (controls == null) {
      Logger.recordOutput("Auto/Trajectory", plan.poses());
      Logger.recordOutput("Auto/Duration", plan.duration());
      int count = 1;
      if (task != null) count = task.points().size();
      Logger.recordOutput("Auto/Gates", count);
    }
  }

  private void reject(Reason issue) {
    if (issue == Reason.MANUAL_OVERRIDE) finish(Result.MANUAL_OVERRIDE, issue);
    else finish(Result.FAULT, issue);
  }

  private void finish(Result status, Reason issue) {
    result = DriveCommands.stop(drive, status);
    reason = issue;
    Logger.recordOutput("Pathfinding/Stage", "EXIT");
    logResult();
  }

  @Override
  public void onExit() {
    Logger.recordOutput("Pathfinding/ReferenceSpeedMps", 0.);
    planner.cancel();
    if (result != Result.SUCCESS) withdraw.run();
    drive.stop();
    if (controls != null && (controls.pathfindHeld() || controls.alignmentHeld())) {
      controls.suppressAssist();
    }
  }

  @Override
  public void onCancel() {
    if (result != Result.RUNNING) return;
    result = Result.CANCELLED;
    reason = cancellation();
    Logger.recordOutput("Pathfinding/Stage", "EXIT");
    logResult();
  }

  private Reason cancellation() {
    if (!RobotState.isEnabled()) return Reason.DISABLED;
    if (controls == null) return Reason.INTERRUPTED;
    if (!controls.connected()) return Reason.DISCONNECTED;
    if (controls.xLock()) return Reason.LOCKED;
    if (controls.alignmentHeld()) return Reason.ASSIST_CONFLICT;
    if (!controls.pathfindHeld()) return Reason.RELEASED;
    return Reason.INTERRUPTED;
  }

  private void logStart(Pose2d pose) {
    var limits = planner.limits();
    Logger.recordOutput("Pathfinding/SpeedLimit", limits.maxVelocityMPS());
    Logger.recordOutput("Pathfinding/AccelerationLimit", limits.maxAccelerationMPSSq());
    Logger.recordOutput("Pathfinding/OmegaLimit", limits.maxAngularVelocityRadPerSec());
    Logger.recordOutput(
        "Pathfinding/AngularAccelerationLimit", limits.maxAngularAccelerationRadPerSecSq());
    Logger.recordOutput("Pathfinding/StartPose", pose);
    Logger.recordOutput("Pathfinding/ReferenceSpeedMps", 0.);
    Logger.recordOutput("Pathfinding/TargetPose", pose);
    Logger.recordOutput("Pathfinding/Trajectory", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/ErrorMeters", 0.);
    Logger.recordOutput("Pathfinding/WaitSeconds", 0.);
    Logger.recordOutput("Pathfinding/RejectReason", "");
    Logger.recordOutput("Pathfinding/GenerationError", "");
    Logger.recordOutput("Pathfinding/SubmitMs", 0.);
    Logger.recordOutput("Pathfinding/ReceiveMs", 0.);
    Logger.recordOutput("Pathfinding/StepMs", 0.);
    Logger.recordOutput("Pathfinding/ValidateMs", 0.);
    Logger.recordOutput("Pathfinding/GenerateMs", 0.);
    if (controls == null) {
      Logger.recordOutput("Pathfinding/Source", "AUTO");
      resetAuto();
    } else {
      Logger.recordOutput("Pathfinding/Source", "TELEOP");
    }
    logResult();
  }

  private void logResult() {
    Logger.recordOutput("Pathfinding/Result", result.name());
    Logger.recordOutput("Pathfinding/Reason", reason.name());
    if (controls == null) {
      Logger.recordOutput("Auto/Result", result.name());
      Logger.recordOutput("Auto/Reason", reason.name());
    }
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
