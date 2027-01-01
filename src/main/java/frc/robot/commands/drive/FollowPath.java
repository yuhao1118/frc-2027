// 在已知净空的局部区域内连续通过一串 waypoint。原生 followPath 负责交接和停车。
// 不搜索点间通路。需要重新绕障时由 OpMode 调用 PathfindToPose。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.PathPlannerBridge.DEFAULT_STOP_TIMEOUT_SECONDS;
import static frc.robot.pathplanning.PathPlannerBridge.STALL_TIMEOUT_SECONDS;
import static frc.robot.pathplanning.PathPlannerBridge.STOP_STABILITY_SECONDS;
import static frc.robot.pathplanning.PathPlannerBridge.buildPath;
import static frc.robot.pathplanning.PathPlannerBridge.recordExit;
import static frc.robot.pathplanning.PathPlannerBridge.recordGoals;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath.DistanceTransition;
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

public final class FollowPath implements Command {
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
    checkConfigurable();
    constraints = constraints.min(requested);
    return this;
  }

  public FollowPath withHandoffDistance(double meters) {
    checkConfigurable();
    handoff = new DistanceTransition(meters);
    return this;
  }

  /** 原生运动结束后等待实测停稳的上限，默认 2 秒。 */
  public FollowPath withStopTimeout(double seconds) {
    checkConfigurable();
    if (!Double.isFinite(seconds) || seconds <= 0) {
      throw new IllegalArgumentException("Stop timeout must be finite and positive");
    }
    stopTimeoutSeconds = seconds;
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

  private void checkConfigurable() {
    if (configurationLocked) {
      throw new IllegalStateException(name() + " already in use");
    }
  }

  @Override
  public void run(Coroutine cycle) {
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

    var commands = paths.createCommands(gains.get(), this::allowed);
    var path = buildPath(poses, constraints, handoff);
    var motion = commands.followPath(path);
    var still = new Debouncer(STALL_TIMEOUT_SECONDS);
    BooleanSupplier interrupted =
        () -> {
          stalled = still.calculate(paths.isStationary());
          return stalled || !allowed();
        };
    var run = cycle.await(motion.until(interrupted).named("Follow waypoints"));

    if (stalled) {
      recordExit("TIMEOUT", "STALLED");
      return;
    }
    if (!run.successful()) {
      recordExit("FAULT", "UNSAFE");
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
    return "FollowPath";
  }
}
