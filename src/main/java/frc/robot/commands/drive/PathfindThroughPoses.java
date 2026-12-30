// 从一串必经位姿构建原生路径，或直接执行调用方给出的条件图和事件。
// 只有真正离开条件节点才记一次经过，绕障拐点不计数。末点等待实测停稳。
package frc.robot.commands.drive;

import static frc.robot.commands.drive.PathfindToPose.canDrive;
import static frc.robot.commands.drive.PathfindToPose.exit;
import static frc.robot.commands.drive.PathfindToPose.parked;
import static frc.robot.commands.drive.PathfindToPose.recordGoals;
import static frc.robot.commands.drive.PathfindToPose.stationary;

import com.pathplanner.lib.commandsv3.AutoBindings;
import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.ConditionTransition;
import com.pathplanner.lib.path.PathPlannerPath.DistanceTransition;
import com.pathplanner.lib.path.PathPlannerPath.PathNode;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.pathplanning.PathPlannerBridge;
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
  private final PathPlannerPath authored;

  private PathConstraints constraints;
  private DistanceTransition handoff;
  private boolean forwardOnly;
  private boolean configurationLocked;
  private BooleanSupplier permitted = () -> true;
  private String task = name();
  private boolean previewing;

  private PathFollower follower;
  private ChassisVelocities request;
  private int passed;

  public PathfindThroughPoses(
      PathPlannerBridge paths, List<Pose2d> waypoints, DoubleSupplier clock) {
    this.paths = paths;
    state = paths.poseState();
    grid = paths.grid();
    this.clock = clock;
    if (waypoints.isEmpty()) {
      throw new IllegalArgumentException("At least one waypoint is required");
    }
    this.waypoints = List.copyOf(waypoints);
    constraints = paths.pathConstraints();
    bindings = new AutoBindings();
    bindings.registerCondition(PathPlannerBridge.AT_WAYPOINT, this::atWaypoint);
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
    authored = path;
    bindings.validateConditions(path.conditionNames());
    waypoints =
        path.nodes().stream()
            .filter(
                node -> {
                  var exits = path.outgoing(node.id());
                  boolean conditional =
                      exits.stream()
                          .anyMatch(edge -> edge.transition() instanceof ConditionTransition);
                  return exits.isEmpty() || conditional;
                })
            .map(PathfindThroughPoses::poseOf)
            .toList();
  }

  /** 约束作用于传入的必经位姿。沿途绕障拐点保持原生搜索约束。 */
  public PathfindThroughPoses withPathConstraints(PathConstraints requested) {
    checkWaypointOptions();
    constraints = constraints.min(requested);
    return this;
  }

  public PathfindThroughPoses withHandoffDistance(double meters) {
    checkWaypointOptions();
    if (meters <= 0) {
      throw new IllegalArgumentException("Handoff distance must be positive");
    }
    handoff = new DistanceTransition(meters);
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
    configurationLocked = true;
    recordGoals(task, waypoints, "RUNNING");
    var gains = paths.followerGains();
    var start = state.getPose().getTranslation();
    boolean canStart = grid.isCellFree(start) && stationary(state.getVelocity());
    boolean allowed = permitted.getAsBoolean() && canDrive(state, grid);
    if (!canStart || !allowed || gains.isEmpty()) {
      exit("FAULT", "INVALID_START");
      return;
    }

    for (var goal : waypoints) {
      boolean validHeading = Double.isFinite(goal.getRotation().getRadians());
      if (!validHeading || !grid.isCellFree(goal.getTranslation())) {
        exit("FAULT", "INVALID_GOAL");
        return;
      }
    }

    var path = plan(cycle, start);
    if (path == null) {
      return;
    }
    var tuning = gains.get();
    bindings.withEvents(() -> follower = paths.newFollower(path, tuning, bindings));
    var route = path.nodes().stream().map(PathfindThroughPoses::poseOf).toArray(Pose2d[]::new);
    Logger.recordOutput("Pathfinding/Stage", "FOLLOWING");
    Logger.recordOutput("Pathfinding/Route", route);
    Logger.recordOutput("Pathfinding/Node", path.root().id());

    double closest = Double.POSITIVE_INFINITY;
    double deadline = clock.getAsDouble() + 2;
    double stableSince = Double.NaN;
    boolean parking = false;
    while (true) {
      if (!permitted.getAsBoolean() || !canDrive(state, grid)) {
        exit("FAULT", "UNSAFE");
        return;
      }
      boolean wasFinished = follower.isFinished();
      bindings.withEvents(this::follow);
      if (!Drive.finite(request)) {
        exit("FAULT", "INVALID_OUTPUT");
        return;
      }

      double now = clock.getAsDouble();
      var target = follower.targetPose();
      var error = target.relativeTo(state.getPose());
      Logger.recordOutput("Pathfinding/TargetPose", target);
      if (!wasFinished && follower.isFinished()) {
        Logger.recordOutput("Pathfinding/Stage", "SETTLING");
      }

      // 第一次进入末点 10 cm 后，转向和漂移都不再延长停车期限。
      if (!parking) {
        var id = follower.targetNode().id();
        double remaining = error.getTranslation().getNorm() + path.distanceToEnd(id);
        parking = remaining <= .10 && path.outgoing(id).isEmpty();
        if (parking || remaining < closest - .01) {
          closest = remaining;
          deadline = now + 2;
        }
      }
      if (now >= deadline) {
        exit("TIMEOUT", "NOT_SETTLED");
        return;
      }

      if (!follower.isFinished() || !parked(error, state.getVelocity())) {
        stableSince = Double.NaN;
      } else if (Double.isNaN(stableSince)) {
        stableSince = now;
      } else if (now - stableSince >= .10) {
        Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[] {target});
        exit("SUCCESS", "SETTLED");
        return;
      }
      paths.drive().runVelocity(request);
      cycle.yield();
    }
  }

  private PathPlannerPath plan(Coroutine cycle, Translation2d start) {
    if (authored != null) {
      // 原生图按作者定义的分支行驶，入口被挡时不能触发首点事件。
      var entry = authored.root().waypoint().position();
      if (!grid.isSegmentFree(start, entry)) {
        exit("FAULT", "NO_ROUTE");
        return null;
      }
      return authored;
    }

    Logger.recordOutput("Pathfinding/Stage", "PLANNING");
    var finder = grid.pathfinder();
    PathBuilder path = null;
    var from = start;
    for (int i = 0; i < waypoints.size(); i++) {
      var goal = waypoints.get(i);
      var to = goal.getTranslation();
      finder.setStartPosition(from);
      finder.setGoalPosition(to);
      var segment = finder.getCurrentPath(paths.pathConstraints(), goal.getRotation());
      if (segment == null) {
        exit("FAULT", "NO_ROUTE");
        return null;
      }
      // 准备跨越多拍。地图改变时，不能用临时邻格代替必经点。
      var nodes = segment.nodes();
      var actualStart = nodes.getFirst().waypoint().position();
      var actualEnd = nodes.getLast().waypoint().position();
      if (!from.equals(actualStart) || !to.equals(actualEnd)) {
        exit("FAULT", "BLOCKED_WAYPOINT");
        return null;
      }
      path = PathPlannerBridge.appendSegment(path, nodes, i + 1, constraints, handoff);
      from = to;

      // 每拍最多搜索一段，准备期间停车并允许撤销。
      paths.drive().stop();
      cycle.yield();
      boolean ready = canDrive(state, grid) && stationary(state.getVelocity());
      if (!ready || !permitted.getAsBoolean()) {
        exit("FAULT", "UNSAFE");
        return null;
      }
    }
    return path.build();
  }

  private void follow() {
    var before = follower.targetNode();
    var pose = state.getPose();
    var speed = state.getVelocity();
    if (authored != null) {
      request = follower.calculate(pose, speed);
    } else {
      request = follower.calculate(pose, speed, grid.pathfinder(), paths.pathConstraints());
    }

    var after = follower.targetNode();
    if (before == after) {
      return;
    }
    Logger.recordOutput("Pathfinding/Node", after.id());
    for (var edge : follower.path().outgoing(before.id())) {
      boolean selected = edge.targetId().equals(after.id());
      if (selected && edge.transition() instanceof ConditionTransition) {
        passed++;
        Logger.recordOutput("Pathfinding/Passed", passed);
        break;
      }
    }
  }

  private static Pose2d poseOf(PathNode node) {
    var point = node.waypoint();
    return new Pose2d(point.position(), point.rotation());
  }

  private boolean atWaypoint() {
    var error = state.getPose().relativeTo(follower.targetPose());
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

  public int passed() {
    return passed;
  }

  public void recordPreview() {
    if (!previewing) {
      configurationLocked = true;
      previewing = true;
      recordGoals(task, waypoints, "");
      Logger.recordOutput("Pathfinding/Stage", "PREVIEW");
    }
  }

  public void clearPreview() {
    if (previewing) {
      previewing = false;
      recordGoals("", List.of(), "");
      Logger.recordOutput("Pathfinding/Stage", "INACTIVE");
    }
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
