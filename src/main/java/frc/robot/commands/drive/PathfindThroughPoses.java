// 从一串必经位姿构建原生路径，或直接执行调用方给出的条件图和事件。
// 只有真正离开条件节点才记一次经过，绕障拐点不计数。末点等待实测停稳。
package frc.robot.commands.drive;

import static frc.robot.commands.drive.PathfindToPose.FOLLOWER_TOLERANCE;

import com.pathplanner.lib.commandsv3.AutoBindings;
import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.ConditionTransition;
import com.pathplanner.lib.path.PathPlannerPath.PathNode;
import frc.robot.commands.drive.PathfindToPose.Progress;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.pathplanning.PathPlannerBridge;
import frc.robot.pathplanning.WaypointPath;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class PathfindThroughPoses implements Command {
  private final PathPlannerBridge paths;
  private final PoseState state;
  private final FieldNavigationGrid grid;
  private final DoubleSupplier clock;
  private final AutoBindings bindings;
  private final List<Pose2d> waypoints;
  private final WaypointPath planned;
  private final PathPlannerPath authored;

  private PathConstraints waypointLimits;
  private double handoffMeters;
  private boolean forwardOnly;
  private boolean configurationLocked;
  private BooleanSupplier permitted = () -> true;
  private String task = name();
  private boolean previewing;

  private PathFollower follower;
  private ChassisVelocities request;
  private int passed;
  private int searches;

  public PathfindThroughPoses(
      PathPlannerBridge paths, List<Pose2d> waypoints, DoubleSupplier clock) {
    this.paths = paths;
    state = paths.poseState();
    grid = paths.grid();
    this.clock = clock;
    this.waypoints = List.copyOf(waypoints);
    waypointLimits = paths.limits();
    bindings = new AutoBindings();
    planned = new WaypointPath(this.waypoints, bindings, this::reached);
    authored = null;
  }

  /** 需要分支或机构事件时，直接使用任务定义的原生路径及其绑定。 */
  public PathfindThroughPoses(
      PathPlannerBridge paths, PathPlannerPath path, AutoBindings bindings, DoubleSupplier clock) {
    this.paths = paths;
    state = paths.poseState();
    grid = paths.grid();
    this.clock = clock;
    this.bindings = bindings;
    planned = null;
    authored = path;
    bindings.validateConditions(path.conditionNames());
    waypoints =
        path.nodes().stream()
            .filter(
                node ->
                    path.outgoing(node.id()).isEmpty()
                        || path.outgoing(node.id()).stream()
                            .anyMatch(edge -> edge.transition() instanceof ConditionTransition))
            .map(PathfindThroughPoses::poseOf)
            .toList();
  }

  /** 只收紧必经点的速度。普通拐点仍用本车的原生搜索约束。 */
  public PathfindThroughPoses withWaypointSpeedLimit(double metersPerSecond) {
    checkWaypointOptions();
    waypointLimits = paths.limitsAtSpeed(metersPerSecond);
    return this;
  }

  public PathfindThroughPoses withHandoffDistance(double meters) {
    checkWaypointOptions();
    if (!Double.isFinite(meters) || meters <= 0) {
      throw new IllegalArgumentException("Handoff distance must be finite and positive");
    }
    handoffMeters = meters;
    return this;
  }

  public PathfindThroughPoses requireForwardMotion() {
    checkWaypointOptions();
    forwardOnly = true;
    return this;
  }

  public PathfindThroughPoses logAs(String taskName) {
    checkConfigurable();
    task = Objects.requireNonNull(taskName);
    return this;
  }

  public PathfindThroughPoses onlyWhile(BooleanSupplier condition) {
    checkConfigurable();
    permitted = Objects.requireNonNull(condition);
    return this;
  }

  private void checkWaypointOptions() {
    checkConfigurable();
    if (authored != null) {
      throw new IllegalStateException("Configure constraints and conditions on the native path");
    }
  }

  private void checkConfigurable() {
    if (configurationLocked) {
      throw new IllegalStateException("PathfindThroughPoses already in use");
    }
  }

  @Override
  public void run(Coroutine cycle) {
    previewing = false;
    passed = 0;
    searches = 0;
    startTask("RUNNING");
    var tuning = paths.followerGains();
    var start = state.getPose().getTranslation();
    if (tuning.isEmpty()
        || !Progress.stationary(state.getVelocity())
        || !available()
        || !grid.isCellFree(start)
        || !safe()) {
      exit("FAULT", "INVALID_START");
      return;
    }

    var progress = new Progress(clock.getAsDouble());
    var path = prepare(cycle, start);
    if (path == null) {
      return;
    }
    bindings.withEvents(
        () ->
            follower =
                paths.newFollower(path, tuning.get(), bindings::condition, bindings.pathEvents()));
    recordRoute(path);
    Logger.recordOutput("Pathfinding/Node", path.root().id());
    Logger.recordOutput("Pathfinding/Ready", true);
    while (true) {
      if (!safe()) {
        exit("FAULT", "UNSAFE");
        return;
      }
      var before = follower.targetNode();
      bindings.withEvents(this::follow);
      if (before != follower.targetNode()) {
        recordTransition(before, follower.targetNode());
      }
      if (!Drive.finite(request)) {
        exit("FAULT", "INVALID_OUTPUT");
        return;
      }
      double now = clock.getAsDouble();
      String stage = follower.isFinished() ? "SETTLING" : "FOLLOWING";
      var target = follower.targetPose();
      if (progress.timedOut(now, state.getPose(), follower)) {
        exit("TIMEOUT", "NOT_SETTLED");
        return;
      }
      double stable = progress.stableSeconds(now, state, follower);
      Logger.recordOutput("Pathfinding/Stage", stage);
      Logger.recordOutput("Pathfinding/TargetPose", target);
      Logger.recordOutput("Pathfinding/StableSeconds", stable);
      if (stable >= .10) {
        Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[] {target});
        exit("SUCCESS", "SETTLED");
        return;
      }
      paths.drive().runVelocity(request);
      cycle.yield();
    }
  }

  private PathPlannerPath prepare(Coroutine cycle, Translation2d start) {
    if (authored != null) {
      // 手写图自行选择通路。起点到第一节点有障碍时不派发事件。
      if (!grid.isSegmentFree(start, authored.root().waypoint().position())) {
        exit("FAULT", "NO_ROUTE");
        return null;
      }
      return authored;
    }
    Logger.recordOutput("Pathfinding/Stage", "PLANNING");
    var finder = grid.pathfinder();
    var from = start;
    for (int i = 0; i < waypoints.size(); i++) {
      var goal = waypoints.get(i);
      finder.setStartPosition(from);
      finder.setGoalPosition(goal.getTranslation());
      long before = System.nanoTime();
      var segment =
          finder.getPathUpdate(
              from, null, null, paths.limits(), goal.getRotation(), FOLLOWER_TOLERANCE);
      Logger.recordOutput("Performance/Pathfinding/SearchMs", (System.nanoTime() - before) * 1e-6);
      Logger.recordOutput("Pathfinding/SearchCount", ++searches);
      if (!planned.setSegment(i, from, segment)) {
        exit("FAULT", "NO_ROUTE");
        return null;
      }
      // 每拍只做一段同步搜索，等待时仍可响应取消或失去定位。
      from = goal.getTranslation();
      paths.drive().stop();
      cycle.yield();
      if (!safe() || !Progress.stationary(state.getVelocity())) {
        exit("FAULT", "UNSAFE");
        return null;
      }
    }
    return planned.build(waypointLimits, handoffMeters);
  }

  private void follow() {
    var pose = state.getPose();
    var speed = state.getVelocity();
    if (authored != null) {
      request = follower.calculate(pose, speed);
    } else {
      request = follower.calculate(pose, speed, grid.pathfinder(), paths.limits());
    }
  }

  private boolean reached(Pose2d goal) {
    var pose = state.getPose();
    var error = pose.relativeTo(goal);
    boolean atMark = error.getTranslation().getNorm() <= .08;
    boolean facing = Math.abs(error.getRotation().getRadians()) <= Math.toRadians(1.2);
    if (!atMark || !facing) {
      return false;
    }

    var measured = state.getVelocity();
    if (!forwardOnly) {
      return Math.hypot(measured.vx, measured.vy) > .10;
    }
    // 在目标坐标系中，+X 就是指定的通过方向。
    return measured.toFieldRelative(error.getRotation()).vx > .10;
  }

  private boolean available() {
    for (var mark : waypoints) {
      var position = mark.getTranslation();
      if (!Double.isFinite(mark.getRotation().getRadians()) || !grid.isCellFree(position)) {
        return false;
      }
    }
    return true;
  }

  private boolean safe() {
    if (RobotState.isEStopped() || !permitted.getAsBoolean() || !state.precise()) {
      return false;
    }
    var pose = state.getPose();
    return Double.isFinite(pose.getRotation().getRadians())
        && Drive.finite(state.getVelocity())
        && grid.contains(pose.getTranslation());
  }

  private void recordTransition(PathNode before, PathNode after) {
    Logger.recordOutput("Pathfinding/Node", after.id());
    for (var edge : follower.path().outgoing(before.id())) {
      if (edge.targetId().equals(after.id()) && edge.transition() instanceof ConditionTransition) {
        Logger.recordOutput("Pathfinding/Passed", ++passed);
        Logger.recordOutput("Pathfinding/PassedId", before.id());
        return;
      }
    }
  }

  private static Pose2d poseOf(PathNode node) {
    var point = node.waypoint();
    return new Pose2d(point.position(), point.rotation());
  }

  private static void recordRoute(PathPlannerPath path) {
    var route = path.nodes().stream().map(PathfindThroughPoses::poseOf).toArray(Pose2d[]::new);
    Logger.recordOutput("Pathfinding/Route", route);
  }

  public int passed() {
    return passed;
  }

  public void recordPreview() {
    if (!previewing) {
      startTask("");
      Logger.recordOutput("Pathfinding/Stage", "PREVIEW");
      previewing = true;
    }
  }

  private void startTask(String result) {
    configurationLocked = true;
    Logger.recordOutput("Pathfinding/Name", task);
    Logger.recordOutput("Pathfinding/Source", "AUTONOMOUS");
    Logger.recordOutput("Pathfinding/GoalPose", waypoints.getLast());
    Logger.recordOutput("Pathfinding/TargetPose", waypoints.getFirst());
    Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Waypoints", waypoints.toArray(Pose2d[]::new));
    Logger.recordOutput("Pathfinding/Route", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Ready", false);
    Logger.recordOutput("Pathfinding/StableSeconds", 0.);
    Logger.recordOutput("Pathfinding/Replans", 0);
    Logger.recordOutput("Pathfinding/SearchCount", 0);
    Logger.recordOutput("Pathfinding/Passed", 0);
    Logger.recordOutput("Pathfinding/PassedId", "");
    Logger.recordOutput("Pathfinding/Node", "");
    Logger.recordOutput("Pathfinding/Reason", "");
    Logger.recordOutput("Pathfinding/Result", result);
  }

  public void clearPreview() {
    if (previewing) {
      previewing = false;
      Logger.recordOutput("Pathfinding/Stage", "INACTIVE");
      Logger.recordOutput("Pathfinding/Name", "");
      Logger.recordOutput("Pathfinding/Source", "");
      Logger.recordOutput("Pathfinding/GoalPose", Pose2d.ZERO);
      Logger.recordOutput("Pathfinding/TargetPose", Pose2d.ZERO);
      Logger.recordOutput("Pathfinding/Waypoints", new Pose2d[0]);
      Logger.recordOutput("Pathfinding/Route", new Pose2d[0]);
    }
  }

  private void exit(String result, String reason) {
    Logger.recordOutput("Pathfinding/Stage", "EXIT");
    Logger.recordOutput("Pathfinding/Reason", reason);
    Logger.recordOutput("Pathfinding/Result", result);
  }

  @Override
  public void onCancel() {
    exit("CANCELLED", "CANCELLED");
  }

  @Override
  public void onExit() {
    paths.drive().stop();
    if (follower != null) {
      bindings.withEvents(follower::stop);
      follower = null;
    }
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(paths.drive());
  }

  @Override
  public String name() {
    return "PathfindThroughPoses";
  }
}
