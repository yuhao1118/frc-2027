// 单点交给原生 PathPlannerCommands 寻路、重算和停车。
// 库可能停在附近空格。导航只确认本次落点，机构还要核对原工位。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.PathPlannerBridge.DEFAULT_STOP_TIMEOUT_SECONDS;
import static frc.robot.pathplanning.PathPlannerBridge.FOLLOWER_TOLERANCE;
import static frc.robot.pathplanning.PathPlannerBridge.STALL_TIMEOUT_SECONDS;
import static frc.robot.pathplanning.PathPlannerBridge.STOP_STABILITY_SECONDS;
import static frc.robot.pathplanning.PathPlannerBridge.recordExit;
import static frc.robot.pathplanning.PathPlannerBridge.recordGoals;

import com.pathplanner.lib.controllers.MotionResult;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.pathfinding.Pathfinding;
import frc.robot.pathplanning.PathPlannerBridge;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;

public final class PathfindToPose implements Command {
  private final PathPlannerBridge paths;
  private final Pose2d goal;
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
  private BooleanSupplier manualOverride = () -> false;
  private MotionResult result;

  public PathfindToPose(PathPlannerBridge paths, Pose2d goal, DoubleSupplier clock) {
    this.paths = paths;
    this.goal = Objects.requireNonNull(goal);
    this.clock = clock;
    constraints = paths.pathConstraints();
  }

  public PathfindToPose withPathConstraints(PathConstraints requested) {
    checkConfigurable();
    constraints = constraints.min(requested);
    return this;
  }

  /** 原生运动结束后等待实测停稳的上限，默认 2 秒。 */
  public PathfindToPose withStopTimeout(double seconds) {
    checkConfigurable();
    if (!Double.isFinite(seconds) || seconds <= 0) {
      throw new IllegalArgumentException("Stop timeout must be finite and positive");
    }
    stopTimeoutSeconds = seconds;
    return this;
  }

  public PathfindToPose logAs(String taskName) {
    task = taskName;
    return this;
  }

  public PathfindToPose onlyWhile(BooleanSupplier condition) {
    permitted = condition;
    return this;
  }

  public PathfindToPose withManualOverride(BooleanSupplier override) {
    manualOverride = override;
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
    recordGoals(task, List.of(goal), "FOLLOWING");

    var grid = paths.grid();
    var gains = paths.readFollowerGains();
    if (!grid.ready()) {
      recordExit("FAULT", "MAP_UNAVAILABLE");
      return;
    }
    // 目标格被占时，原生搜索器可以选择附近的可达落点。
    if (!grid.contains(goal.getTranslation())
        || !Double.isFinite(goal.getRotation().getRadians())) {
      recordExit("FAULT", "INVALID_GOAL");
      return;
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
    var motion =
        commands.pathfindToPose(goal, constraints, FOLLOWER_TOLERANCE, outcome -> result = outcome);
    var still = new Debouncer(STALL_TIMEOUT_SECONDS);
    BooleanSupplier interrupted =
        () -> {
          stalled = still.calculate(paths.isStationary());
          return stalled || !allowed();
        };
    cycle.await(motion.until(interrupted).named("Navigate to goal"));

    if (manualOverride.getAsBoolean()) {
      recordExit("MANUAL_OVERRIDE", "DRIVER");
      return;
    }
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

    var resolved = result.resolvedGoal().orElseThrow();
    Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[] {resolved});
    Logger.recordOutput("Pathfinding/Stage", "SETTLING");
    double deadline = clock.getAsDouble() + stopTimeoutSeconds;
    double stableSince = Double.NaN;
    while (allowed()) {
      double now = clock.getAsDouble();
      if (now >= deadline) {
        recordExit("TIMEOUT", "NOT_SETTLED");
        return;
      }
      if (!paths.withinStopTolerance(resolved)) {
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
    return active
        && !manualOverride.getAsBoolean()
        && permitted.getAsBoolean()
        && paths.canNavigate();
  }

  public boolean succeeded() {
    return succeeded;
  }

  public void recordPreview() {
    if (!previewing) {
      configurationLocked = true;
      previewing = true;
      recordGoals(task, List.of(goal), "PREVIEW");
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
    return "PathfindToPose";
  }
}
