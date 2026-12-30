// 沿原生路径图连续经过任务点。只有当前节点的条件出边真实交接才记一次经过。
// 直线不通时保留原图和事件，只临时绕到当前节点。末点等待实测停稳。
package frc.robot.commands.drive;

import static frc.robot.commands.drive.PathfindToPose.STOP_TOLERANCE;

import com.pathplanner.lib.commandsv3.AutoBindings;
import com.pathplanner.lib.config.PathFollowerGains;
import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.ConditionTransition;
import com.pathplanner.lib.path.PathPlannerPath.PathNode;
import com.pathplanner.lib.path.Waypoint;
import frc.robot.commands.drive.PathfindToPose.Progress;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.ArrayList;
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
import org.wpilib.math.trajectory.TrapezoidProfile;

public final class PathfindThroughPoses implements Command {
  private final Drive drive;
  private final PoseState state;
  private final FieldNavigationGrid grid;
  private final PathPlannerPath path;
  private final AutoBindings bindings;
  private final DoubleSupplier clock;
  private final Pose2d[] waypoints;
  private final Pose2d[] route;
  private BooleanSupplier permitted = () -> true;
  private String task = name();
  private boolean previewing;

  private PathFollowerGains gains;
  private PathFollower follower;
  private PathFollower detour;
  private ChassisVelocities request;
  private int passed;
  private int searches;

  public PathfindThroughPoses(
      Drive drive,
      PoseState state,
      FieldNavigationGrid grid,
      PathPlannerPath path,
      AutoBindings bindings,
      DoubleSupplier clock) {
    this.drive = drive;
    this.state = state;
    this.grid = grid;
    this.path = path.withEndTolerance(STOP_TOLERANCE);
    this.bindings = bindings;
    this.clock = clock;
    bindings.validateConditions(path.conditionNames());
    waypoints =
        path.nodes().stream()
            .filter(
                node ->
                    path.outgoing(node.id()).isEmpty()
                        || path.outgoing(node.id()).stream()
                            .anyMatch(edge -> edge.transition() instanceof ConditionTransition))
            .map(PathfindThroughPoses::poseOf)
            .toArray(Pose2d[]::new);
    route = path.nodes().stream().map(PathfindThroughPoses::poseOf).toArray(Pose2d[]::new);
  }

  private static Pose2d poseOf(PathNode node) {
    var point = node.waypoint();
    return new Pose2d(point.position(), point.rotation());
  }

  public PathfindThroughPoses logAs(String taskName) {
    task = Objects.requireNonNull(taskName);
    return this;
  }

  public PathfindThroughPoses onlyWhile(BooleanSupplier condition) {
    permitted = Objects.requireNonNull(condition);
    return this;
  }

  @Override
  public void run(Coroutine cycle) {
    previewing = false;
    passed = 0;
    searches = 0;
    recordTask();
    var tuning = drive.followerGains();
    var previous = state.getPose().getTranslation();
    if (tuning.isEmpty()
        || !Progress.stationary(state.getVelocity())
        || !available()
        || !safe(previous)) {
      exit("FAULT", "INVALID_START");
      return;
    }

    gains = tuning.get();
    var progress = new Progress(clock.getAsDouble());
    var course = forStart(path, state.getPose(), gains.rotation().kP());
    bindings.withEvents(
        () ->
            follower =
                drive.newFollower(course, gains, bindings::condition, bindings.pathEvents()));
    Logger.recordOutput("Pathfinding/Ready", true);
    while (true) {
      if (!safe(previous)) {
        exit("FAULT", "UNSAFE");
        return;
      }
      previous = state.getPose().getTranslation();
      if (!updateFollower(previous)) {
        exit("FAULT", "NO_ROUTE");
        return;
      }
      var active = detour == null ? follower : detour;
      var target = active.targetPose();
      if (!Drive.finite(request) || !grid.isSegmentFree(previous, target.getTranslation())) {
        exit("FAULT", "UNSAFE_HANDOFF");
        return;
      }
      double now = clock.getAsDouble();
      double afterRoute = 0;
      String stage = follower.isFinished() ? "SETTLING" : "FOLLOWING";
      if (detour != null) {
        afterRoute = follower.path().distanceToEnd(follower.targetNode().id());
        stage = "REJOINING";
      }
      if (progress.timedOut(now, state.getPose(), active, afterRoute)) {
        exit("TIMEOUT", "NOT_SETTLED");
        return;
      }
      double stable = progress.stableSeconds(now, state, follower);
      Logger.recordOutput("Pathfinding/Stage", stage);
      Logger.recordOutput("Pathfinding/TargetPose", target);
      Logger.recordOutput("Pathfinding/StableSeconds", stable);
      if (detour == null && stable >= .10) {
        Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[] {target});
        exit("SUCCESS", "SETTLED");
        return;
      }
      drive.runVelocity(request);
      cycle.yield();
    }
  }

  // 原生跟随器只按距离出边提前减速。连续的位姿条件还要留出从上个实测点转到本点的时间。
  static PathPlannerPath forStart(PathPlannerPath path, Pose2d from, double headingKp) {
    if (path.conditionNames().isEmpty()) {
      return path;
    }
    var points = new ArrayList<PathNode>();
    int first = 0;
    var target = path.root();
    while (true) {
      var exits = path.outgoing(target.id());
      if (exits.size() > 1 || target.waypoint().type() != Waypoint.Type.POSE) {
        return path; // 分支和动态朝向由作者指定约束，启动时不能预判。
      }
      points.add(target);
      if (exits.isEmpty() || exits.getFirst().transition() instanceof ConditionTransition) {
        double speed = turnSpeed(from, target, headingKp);
        points
            .subList(first, points.size())
            .replaceAll(
                node ->
                    node.withMaxVelocity(
                        Math.min(speed, node.waypoint().constraints().maxVelocityMPS())));
        first = points.size();
        from = poseOf(target);
      }
      if (exits.isEmpty()) {
        return new PathPlannerPath(points, path.branches())
            .withAllianceFlipping(path.allowsAllianceFlipping());
      }
      target = path.node(exits.getFirst().targetId());
    }
  }

  private static double turnSpeed(Pose2d from, PathNode target, double kp) {
    var point = target.waypoint();
    var limits = point.constraints();
    double omega = limits.maxAngularVelocityRadPerSec();
    double alpha = limits.maxAngularAccelerationRadPerSecSq();
    double distance = from.getTranslation().getDistance(point.position());
    double angle = Math.abs(point.rotation().minus(from.getRotation()).getRadians());
    double tolerance = target.endTolerance().angleRadians();
    if (angle <= tolerance || distance <= target.endTolerance().distanceMeters()) {
      return Double.POSITIVE_INFINITY;
    }
    if (omega == 0 || alpha == 0 || tolerance == 0) {
      return 0;
    }
    var profile =
        TrapezoidProfile.generate(
            new TrapezoidProfile.Constraints(omega, alpha),
            new TrapezoidProfile.State(),
            new TrapezoidProfile.State(angle, 0));
    // 以平均转速估计比例反馈的滞后，再估算收敛到允许角差的时间。不靠绕行加长的路程提速。
    double lag = angle / profile.duration() / kp;
    double settle = Math.log(Math.max(1, lag / tolerance)) / kp;
    return distance / (profile.duration() + settle);
  }

  // 普通引导点交给跟随器，但必经点和末点不能换成附近的空格。
  private boolean available() {
    for (var mark : waypoints) {
      var position = mark.getTranslation();
      if (!grid.isSegmentFree(position, position)) {
        return false;
      }
    }
    return true;
  }

  private boolean safe(Translation2d previous) {
    if (RobotState.isEStopped() || !permitted.getAsBoolean() || !state.precise()) {
      return false;
    }
    var pose = state.getPose();
    return Double.isFinite(pose.getRotation().getRadians())
        && Drive.finite(state.getVelocity())
        && grid.isSegmentFree(previous, pose.getTranslation());
  }

  private boolean updateFollower(Translation2d position) {
    var before = follower.targetNode();
    if (!grid.canFollow(position, follower.activePathPoses(), .25)) {
      return rejoin(position, before);
    }
    if (detour != null) {
      detour.stop();
      detour = null;
      Logger.recordOutput("Pathfinding/Route", route);
    }

    var pose = state.getPose();
    if (follower.isFinished() && Progress.outside(pose, follower.targetPose())) {
      // 只追回末点，原图上的事件已经结束。
      var target = follower.targetPose();
      var point =
          Waypoint.pose(
              target.getTranslation(), target.getRotation(), before.waypoint().constraints());
      follower =
          drive.newFollower(PathPlannerPath.fromWaypoints(List.of(point), STOP_TOLERANCE), gains);
      before = follower.targetNode();
    }
    bindings.withEvents(() -> request = follower.calculate(pose, state.getVelocity()));
    var after = follower.targetNode();
    if (before != after) {
      recordTransition(before, after);
      if (!grid.isSegmentFree(position, after.waypoint().position())) {
        return rejoin(position, after);
      }
    }
    return true;
  }

  private void recordTransition(PathNode before, PathNode after) {
    Logger.recordOutput("Pathfinding/Node", after.id());
    for (var edge : path.outgoing(before.id())) {
      if (edge.targetId().equals(after.id()) && edge.transition() instanceof ConditionTransition) {
        Logger.recordOutput("Pathfinding/Passed", ++passed);
        Logger.recordOutput("Pathfinding/PassedId", before.id());
        return;
      }
    }
  }

  // 暂停原图，临时绕到当前未完成的点。即使绕行终点被占，也不能替原图放行。
  private boolean rejoin(Translation2d position, PathNode node) {
    var finder = grid.pathfinder();
    var point = node.waypoint();
    var limits = point.constraints();
    boolean reroute = detour == null || !grid.canFollow(position, detour.activePathPoses(), .25);
    if (reroute || finder.isNewPathAvailable()) {
      finder.setStartPosition(position);
      finder.setGoalPosition(point.position());
      long start = System.nanoTime();
      var bypass =
          finder.getPathUpdate(position, null, null, limits, point.rotation(), STOP_TOLERANCE);
      Logger.recordOutput("Performance/Pathfinding/SearchMs", (System.nanoTime() - start) * 1e-6);
      Logger.recordOutput("Pathfinding/SearchCount", ++searches);
      if (bypass == null) {
        return false;
      }
      detour = drive.newFollower(FieldNavigationGrid.withShortHandoffs(bypass), gains);
      var points = bypass.nodes().stream().map(PathfindThroughPoses::poseOf).toArray(Pose2d[]::new);
      Logger.recordOutput("Pathfinding/Replans", searches);
      Logger.recordOutput("Pathfinding/Route", points);
    }
    request = detour.calculate(state.getPose(), state.getVelocity(), finder, limits);
    return true;
  }

  public int passed() {
    return passed;
  }

  public void recordPreview() {
    if (!previewing) {
      recordTask();
      Logger.recordOutput("Pathfinding/Stage", "PREVIEW");
      Logger.recordOutput("Pathfinding/Result", "");
      previewing = true;
    }
  }

  private void recordTask() {
    Logger.recordOutput("Pathfinding/Name", task);
    Logger.recordOutput("Pathfinding/Source", "AUTONOMOUS");
    Logger.recordOutput("Pathfinding/GoalPose", waypoints[waypoints.length - 1]);
    Logger.recordOutput("Pathfinding/TargetPose", route[0]);
    Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Waypoints", waypoints);
    Logger.recordOutput("Pathfinding/Route", route);
    Logger.recordOutput("Pathfinding/Ready", false);
    Logger.recordOutput("Pathfinding/StableSeconds", 0.);
    Logger.recordOutput("Pathfinding/Replans", 0);
    Logger.recordOutput("Pathfinding/SearchCount", 0);
    Logger.recordOutput("Pathfinding/Passed", 0);
    Logger.recordOutput("Pathfinding/PassedId", "");
    Logger.recordOutput("Pathfinding/Node", path.root().id());
    Logger.recordOutput("Pathfinding/Reason", "");
    Logger.recordOutput("Pathfinding/Result", "RUNNING");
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
    drive.stop();
    if (detour != null) {
      detour.stop();
      detour = null;
    }
    if (follower != null) {
      bindings.withEvents(follower::stop);
      follower = null;
    }
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "PathfindThroughPoses";
  }
}
