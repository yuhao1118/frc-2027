// 在已知净空的局部区域内连续通过一串 waypoint。原生 followPath 负责交接和停车。
// 不搜索点间通路。需要重新绕障时由 OpMode 调用 PathfindToPose。
package frc.robot.commands.drive;

import static frc.robot.commands.drive.PathfindToPose.awaitStop;
import static frc.robot.commands.drive.PathfindToPose.canDrive;
import static frc.robot.commands.drive.PathfindToPose.exit;
import static frc.robot.commands.drive.PathfindToPose.recordGoals;
import static frc.robot.commands.drive.PathfindToPose.stationary;
import static frc.robot.pathplanning.PathPlannerBridge.FOLLOWER_TOLERANCE;

import com.pathplanner.lib.commandsv3.PathPlannerCommands;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.DistanceTransition;
import com.pathplanner.lib.path.Waypoint;
import frc.robot.pathplanning.PathPlannerBridge;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;

public sealed class FollowPath implements Command permits PathfindThenFollowPath {
  final PathPlannerBridge paths;
  private final List<Pose2d> poses;
  private final DoubleSupplier clock;
  private PathConstraints constraints;
  private DistanceTransition handoff;
  private BooleanSupplier permitted = () -> true;
  private String task = name();
  private boolean active;
  private boolean succeeded;
  private boolean previewing;

  public FollowPath(PathPlannerBridge paths, List<Pose2d> poses, DoubleSupplier clock) {
    if (poses.isEmpty()) {
      throw new IllegalArgumentException("At least one waypoint is required");
    }
    this.paths = paths;
    this.poses = List.copyOf(poses);
    this.clock = clock;
    constraints = paths.pathConstraints();
  }

  public FollowPath withPathConstraints(PathConstraints requested) {
    constraints = constraints.min(requested);
    return this;
  }

  public FollowPath withHandoffDistance(double meters) {
    handoff = new DistanceTransition(meters);
    return this;
  }

  public FollowPath logAs(String taskName) {
    task = taskName;
    return this;
  }

  public FollowPath onlyWhile(BooleanSupplier condition) {
    permitted = condition;
    return this;
  }

  @Override
  public void run(Coroutine cycle) {
    active = true;
    succeeded = false;
    previewing = false;
    recordGoals(task, poses, "FOLLOWING");
    var gains = paths.readFollowerGains();
    var state = paths.poseState();
    if (!paths.grid().ready()) {
      exit("FAULT", "MAP_UNAVAILABLE");
      return;
    }
    if (gains.isEmpty()) {
      exit("FAULT", "INVALID_GAINS");
      return;
    }
    if (!allowed()) {
      exit("FAULT", "NOT_PERMITTED");
      return;
    }
    if (!paths.grid().isCellFree(state.getPose().getTranslation())) {
      exit("FAULT", "START_BLOCKED");
      return;
    }
    if (!stationary(state.getVelocity())) {
      exit("FAULT", "START_MOVING");
      return;
    }
    for (var pose : poses) {
      boolean free =
          paths.grid().contains(pose.getTranslation())
              && paths.grid().isCellFree(pose.getTranslation());
      if (!free || !Double.isFinite(pose.getRotation().getRadians())) {
        exit("FAULT", "INVALID_GOAL");
        return;
      }
    }

    var commands = paths.createCommands(gains.get(), this::allowed);
    if (follow(cycle, commands, buildPath())) {
      succeeded = awaitStop(cycle, state, poses.getLast(), clock, this::allowed);
    }
  }

  private PathPlannerPath buildPath() {
    var points =
        poses.stream()
            .map(p -> Waypoint.pose(p.getTranslation(), p.getRotation(), constraints))
            .toList();
    if (handoff == null) {
      return PathPlannerPath.fromWaypoints(points, FOLLOWER_TOLERANCE);
    }
    return PathPlannerPath.fromWaypoints(points, handoff, FOLLOWER_TOLERANCE);
  }

  boolean follow(Coroutine cycle, PathPlannerCommands commands, PathPlannerPath path) {
    return awaitMotion(cycle, commands.followPath(path));
  }

  final boolean awaitMotion(Coroutine cycle, Command motion) {
    var state = paths.poseState();
    var stalled = new Debouncer(2);
    var run =
        cycle.await(
            motion
                .until(() -> !allowed() || stalled.calculate(stationary(state.getVelocity())))
                .named("Follow waypoints"));
    if (stalled.calculate(stationary(state.getVelocity()))) {
      exit("TIMEOUT", "STALLED");
      return false;
    }
    if (!run.successful() || !allowed()) {
      exit("FAULT", "UNSAFE");
      return false;
    }
    return true;
  }

  private boolean allowed() {
    return active && permitted.getAsBoolean() && canDrive(paths);
  }

  public boolean succeeded() {
    return succeeded;
  }

  public void recordPreview() {
    if (!previewing) {
      previewing = true;
      recordGoals(task, poses, "PREVIEW");
    }
  }

  public void clearPreview() {
    if (previewing) {
      previewing = false;
      recordGoals("", List.of(), "INACTIVE");
    }
  }

  @Override
  public void onCancel() {
    succeeded = false;
    exit("CANCELLED", "CANCELLED");
  }

  @Override
  public void onExit() {
    active = false;
    paths.drive().stop();
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(paths.drive());
  }

  @Override
  public String name() {
    return "FollowPath";
  }
}
