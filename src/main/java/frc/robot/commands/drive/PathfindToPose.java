// 单点交给原生 PathPlannerCommands 寻路、重算和停车。
// 库可能停在附近空格。导航只确认本次落点，机构还要核对原工位。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.PathPlannerBridge.DEFAULT_STOP_TIMEOUT_SECONDS;
import static frc.robot.pathplanning.PathPlannerBridge.FOLLOWER_TOLERANCE;
import static frc.robot.pathplanning.PathPlannerBridge.STALL_TIMEOUT_SECONDS;
import static frc.robot.pathplanning.PathPlannerBridge.recordExit;
import static frc.robot.pathplanning.PathPlannerBridge.recordGoals;

import com.pathplanner.lib.commandsv3.PathPlannerCommands;
import com.pathplanner.lib.controllers.MotionResult;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.pathfinding.Pathfinding;
import frc.robot.pathplanning.PathPlannerBridge;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;

public final class PathfindToPose implements Command {
  private final PathPlannerBridge bridge;
  private Pose2d goal;
  private PathConstraints constraints;
  private double stopTimeoutSeconds = DEFAULT_STOP_TIMEOUT_SECONDS;
  private BooleanSupplier permitted = () -> true;
  private String task = name();
  private boolean configurationLocked;
  private boolean previewing;
  private boolean stalled;
  private boolean succeeded;
  private BooleanSupplier manualOverride = () -> false;
  private MotionResult motionResult;

  public PathfindToPose(PathPlannerBridge bridge) {
    this.bridge = bridge;
    constraints = bridge.pathConstraints();
  }

  public PathfindToPose withGoalPose(Pose2d goal) {
    checkConfigurable();
    this.goal = Objects.requireNonNull(goal);
    return this;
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
    checkConfigurable();
    task = taskName;
    return this;
  }

  public PathfindToPose onlyWhile(BooleanSupplier condition) {
    checkConfigurable();
    permitted = condition;
    return this;
  }

  public PathfindToPose withManualOverride(BooleanSupplier override) {
    checkConfigurable();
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
    motionResult = null;
    stalled = false;
    succeeded = false;
    previewing = false;
    configurationLocked = true;
    recordGoal("FOLLOWING");

    var gains = bridge.readFollowerGains();
    if (!bridge.checkStart(goal, gains, this::mayDrive)) {
      return;
    }

    Pathfinding.setPathfinder(bridge.grid().pathfinder());
    PathPlannerCommands nativeCommands = bridge.createCommands(cycle, gains.get(), this::mayDrive);
    Command pathfindCommand =
        nativeCommands.pathfindToPose(
            goal, constraints, FOLLOWER_TOLERANCE, outcome -> motionResult = outcome);

    var stallTimer = new Debouncer(STALL_TIMEOUT_SECONDS);
    BooleanSupplier shouldInterrupt =
        () -> {
          stalled = stallTimer.calculate(bridge.isStationary());
          return stalled || !mayDrive();
        };
    cycle.await(pathfindCommand.until(shouldInterrupt).named("Navigate to goal"));

    if (manualOverride.getAsBoolean()) {
      recordExit("MANUAL_OVERRIDE", "DRIVER");
      return;
    }
    if (stalled) {
      recordExit("TIMEOUT", "STALLED");
      return;
    }
    if (motionResult == null || motionResult.status() != MotionResult.Status.REACHED) {
      String reason = motionResult == null ? "NOT_STARTED" : motionResult.status().name();
      recordExit("FAULT", reason);
      return;
    }

    var resolved = motionResult.resolvedGoal().orElseThrow();
    Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[] {resolved});
    succeeded = bridge.awaitStop(cycle, resolved, stopTimeoutSeconds, this::mayDrive);
  }

  private boolean mayDrive() {
    return !manualOverride.getAsBoolean()
        && permitted.getAsBoolean()
        && !RobotState.isEStopped()
        && bridge.hasValidPoseAndVelocity();
  }

  public boolean succeeded() {
    return succeeded;
  }

  private void recordGoal(String stage) {
    List<Pose2d> goals = goal == null ? List.of() : List.of(goal);
    recordGoals(task, goals, stage);
  }

  public void recordPreview() {
    if (!previewing) {
      configurationLocked = true;
      previewing = true;
      recordGoal("PREVIEW");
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
    bridge.drive().stop();
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(bridge.drive());
  }

  @Override
  public String name() {
    return "PathfindToPose";
  }
}
