// 先由库寻路到首个 waypoint，再在同一个原生命令中跟随点列。
// 回调状态覆盖整趟，回调中的位姿属于接近段。停稳仍看点列终点。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.PathPlannerBridge.DEFAULT_STOP_TIMEOUT_SECONDS;
import static frc.robot.pathplanning.PathPlannerBridge.STALL_TIMEOUT_SECONDS;
import static frc.robot.pathplanning.PathPlannerBridge.STOP_STABILITY_SECONDS;
import static frc.robot.pathplanning.PathPlannerBridge.buildPath;
import static frc.robot.pathplanning.PathPlannerBridge.recordExit;
import static frc.robot.pathplanning.PathPlannerBridge.recordGoals;

import com.pathplanner.lib.controllers.MotionResult;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath.DistanceTransition;
import com.pathplanner.lib.pathfinding.Pathfinding;
import frc.robot.pathplanning.PathPlannerBridge;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;

public final class PathfindThenFollowPath implements Command {
  private final PathPlannerBridge paths;
  private final List<Pose2d> poses;
  private final DoubleSupplier clock;
  private PathConstraints constraints;
  private double stopTimeoutSeconds = DEFAULT_STOP_TIMEOUT_SECONDS;
  private BooleanSupplier permitted = () -> true;
  private String task = name();
  private boolean configurationLocked;
  private boolean previewing;
  private boolean active;
  private boolean stalled;
  private boolean succeeded;
  private DistanceTransition handoff;
  private MotionResult result;

  public PathfindThenFollowPath(PathPlannerBridge paths, List<Pose2d> poses, DoubleSupplier clock) {
    if (poses.isEmpty()) {
      throw new IllegalArgumentException("At least one waypoint is required");
    }
    this.paths = paths;
    this.poses = List.copyOf(poses);
    this.clock = clock;
    constraints = paths.pathConstraints();
  }

  public PathfindThenFollowPath withPathConstraints(PathConstraints requested) {
    checkConfigurable();
    constraints = constraints.min(requested);
    return this;
  }

  public PathfindThenFollowPath withHandoffDistance(double meters) {
    checkConfigurable();
    handoff = new DistanceTransition(meters);
    return this;
  }

  /** 原生运动结束后等待实测停稳的上限，默认 2 秒。 */
  public PathfindThenFollowPath withStopTimeout(double seconds) {
    checkConfigurable();
    if (!Double.isFinite(seconds) || seconds <= 0) {
      throw new IllegalArgumentException("Stop timeout must be finite and positive");
    }
    stopTimeoutSeconds = seconds;
    return this;
  }

  public PathfindThenFollowPath logAs(String taskName) {
    task = taskName;
    return this;
  }

  public PathfindThenFollowPath onlyWhile(BooleanSupplier condition) {
    permitted = condition;
    return this;
  }

  private void checkConfigurable() {
    if (configurationLocked) {
      throw new IllegalStateException(name() + " already in use");
    }
  }

  @Override
  public void run(Coroutine cycle) {
    result = null;
    active = true;
    stalled = false;
    succeeded = false;
    previewing = false;
    configurationLocked = true;
    recordGoals(task, poses, "FOLLOWING");

    var grid = paths.grid();
    var gains = paths.readFollowerGains();
    if (!grid.ready()) {
      recordExit("FAULT", "MAP_UNAVAILABLE");
      return;
    }
    for (var pose : poses) {
      var point = pose.getTranslation();
      boolean free = grid.contains(point) && grid.isCellFree(point);
      if (!free || !Double.isFinite(pose.getRotation().getRadians())) {
        recordExit("FAULT", "INVALID_GOAL");
        return;
      }
    }
    if (!grid.isCellFree(paths.poseState().getPose().getTranslation())) {
      recordExit("FAULT", "START_BLOCKED");
      return;
    }
    if (!paths.isStationary()) {
      recordExit("FAULT", "START_MOVING");
      return;
    }
    if (gains.isEmpty()) {
      recordExit("FAULT", "INVALID_GAINS");
      return;
    }
    if (!allowed()) {
      recordExit("FAULT", "NOT_PERMITTED");
      return;
    }

    Pathfinding.setPathfinder(grid.pathfinder());
    var commands = paths.createCommands(gains.get(), this::allowed);
    var path = buildPath(poses, constraints, handoff);
    var motion = commands.pathfindThenFollowPath(path, constraints, outcome -> result = outcome);
    var still = new Debouncer(STALL_TIMEOUT_SECONDS);
    BooleanSupplier interrupted =
        () -> {
          stalled = still.calculate(paths.isStationary());
          return stalled || !allowed();
        };
    cycle.await(motion.until(interrupted).named("Follow waypoints"));

    if (stalled) {
      recordExit("TIMEOUT", "STALLED");
      return;
    }
    if (result == null) {
      recordExit("FAULT", "NOT_STARTED");
      return;
    }
    if (result.status() != MotionResult.Status.REACHED) {
      recordExit("FAULT", result.status().name());
      return;
    }

    var goal = poses.getLast();
    Logger.recordOutput("Pathfinding/Stage", "SETTLING");
    double deadline = clock.getAsDouble() + stopTimeoutSeconds;
    double stableSince = Double.NaN;
    while (allowed()) {
      double now = clock.getAsDouble();
      if (now >= deadline) {
        recordExit("TIMEOUT", "NOT_SETTLED");
        return;
      }
      if (!paths.withinStopTolerance(goal)) {
        stableSince = Double.NaN;
      } else if (Double.isNaN(stableSince)) {
        stableSince = now;
      } else if (now - stableSince >= STOP_STABILITY_SECONDS) {
        recordExit("SUCCESS", "SETTLED");
        succeeded = true;
        return;
      }
      cycle.yield();
    }
    recordExit("FAULT", "UNSAFE");
  }

  // 退出后拦住原生子命令迟到的轮组请求。
  private boolean allowed() {
    return active && permitted.getAsBoolean() && paths.canNavigate();
  }

  public boolean succeeded() {
    return succeeded;
  }

  public void recordPreview() {
    if (!previewing) {
      configurationLocked = true;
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
    recordExit("CANCELLED", "CANCELLED");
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
    return "PathfindThenFollowPath";
  }
}
