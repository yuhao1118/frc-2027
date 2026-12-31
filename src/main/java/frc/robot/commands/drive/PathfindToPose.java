// 单点交给原生 PathPlannerCommands 寻路、重算和停车。
// 库可能停在附近空格。导航只确认本次落点，机构还要核对原工位。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.PathPlannerBridge.FOLLOWER_TOLERANCE;

import com.pathplanner.lib.controllers.MotionResult;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.pathfinding.Pathfinding;
import frc.robot.pathplanning.PathPlannerBridge;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class PathfindToPose implements Command {
  private final PathPlannerBridge paths;
  private final Pose2d goal;
  private final DoubleSupplier clock;
  private PathConstraints constraints;
  private BooleanSupplier permitted = () -> true;
  private BooleanSupplier manualOverride = () -> false;
  private String task = name();
  private MotionResult result;
  private boolean active;
  private boolean succeeded;
  private boolean previewing;
  private boolean configurationLocked;

  public PathfindToPose(PathPlannerBridge paths, Pose2d goal, DoubleSupplier clock) {
    this.paths = paths;
    this.goal = goal;
    this.clock = clock;
    constraints = paths.pathConstraints();
  }

  public PathfindToPose withPathConstraints(PathConstraints requested) {
    if (configurationLocked) {
      throw new IllegalStateException("PathfindToPose already in use");
    }
    constraints = constraints.min(requested);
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

  @Override
  public void run(Coroutine cycle) {
    active = true;
    succeeded = false;
    result = null;
    previewing = false;
    configurationLocked = true;
    recordGoals(task, List.of(goal), "FOLLOWING");
    var grid = paths.grid();
    var state = paths.poseState();
    var gains = paths.readFollowerGains();
    if (!grid.ready()) {
      exit("FAULT", "MAP_UNAVAILABLE");
      return;
    }
    if (!grid.contains(goal.getTranslation())
        || !Double.isFinite(goal.getRotation().getRadians())) {
      exit("FAULT", "INVALID_GOAL");
      return;
    }
    if (!grid.isCellFree(state.getPose().getTranslation())) {
      exit("FAULT", "START_BLOCKED");
      return;
    }
    if (!stationary(state.getVelocity())) {
      exit("FAULT", "START_MOVING");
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

    Pathfinding.setPathfinder(grid.pathfinder());
    var commands = paths.createCommands(gains.get(), this::allowed);
    var motion =
        commands.pathfindToPose(goal, constraints, FOLLOWER_TOLERANCE, outcome -> result = outcome);
    var stalled = new Debouncer(2);
    cycle.await(
        motion
            .until(() -> !allowed() || stalled.calculate(stationary(state.getVelocity())))
            .named("Navigate to goal"));
    if (manualOverride.getAsBoolean()) {
      exit("MANUAL_OVERRIDE", "DRIVER");
      return;
    }
    if (stalled.calculate(stationary(state.getVelocity()))) {
      exit("TIMEOUT", "STALLED");
      return;
    }
    if (result == null || result.status() != MotionResult.Status.REACHED) {
      String reason = result == null ? "NOT_STARTED" : result.status().name();
      exit("FAULT", reason);
      return;
    }

    var resolved = result.resolvedGoal().orElseThrow();
    Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[] {resolved});
    succeeded = awaitStop(cycle, state, resolved, clock, this::allowed);
  }

  private boolean allowed() {
    return active && !manualOverride.getAsBoolean() && permitted.getAsBoolean() && canDrive(paths);
  }

  static boolean canDrive(PathPlannerBridge paths) {
    var state = paths.poseState();
    var pose = state.getPose();
    boolean localized = state.precise() && Double.isFinite(pose.getRotation().getRadians());
    boolean healthy = !RobotState.isEStopped() && Drive.finite(state.getVelocity());
    return healthy && localized && paths.grid().contains(pose.getTranslation());
  }

  static boolean stationary(ChassisVelocities speed) {
    return Math.hypot(speed.vx, speed.vy) <= .10 && Math.abs(speed.omega) <= .12;
  }

  // 原生停车只发零速。用实测位置、速度和航向确认车确实停住。
  static boolean awaitStop(
      Coroutine cycle,
      PoseState state,
      Pose2d goal,
      DoubleSupplier clock,
      BooleanSupplier allowed) {
    Logger.recordOutput("Pathfinding/Stage", "SETTLING");
    double deadline = clock.getAsDouble() + 2;
    double stableSince = Double.NaN;
    while (allowed.getAsBoolean()) {
      double now = clock.getAsDouble();
      if (now >= deadline) {
        exit("TIMEOUT", "NOT_SETTLED");
        return false;
      }
      var error = goal.relativeTo(state.getPose());
      var speed = state.getVelocity();
      double angle = error.getRotation().getRadians();
      double limit = FOLLOWER_TOLERANCE.angleRadians();
      boolean aligned = Math.abs(angle) <= limit && Math.abs(angle - .10 * speed.omega) <= limit;
      boolean parked = aligned && error.getTranslation().getNorm() <= .01 && stationary(speed);
      if (!parked) {
        stableSince = Double.NaN;
      } else if (Double.isNaN(stableSince)) {
        stableSince = now;
      } else if (now - stableSince >= .10) {
        exit("SUCCESS", "SETTLED");
        return true;
      }
      cycle.yield();
    }
    exit("FAULT", "UNSAFE");
    return false;
  }

  public boolean succeeded() {
    return succeeded;
  }

  static void recordGoals(String task, List<Pose2d> goals, String stage) {
    var goal = goals.isEmpty() ? Pose2d.ZERO : goals.getLast();
    Logger.recordOutput("Pathfinding/Name", task);
    Logger.recordOutput("Pathfinding/GoalPose", goal);
    Logger.recordOutput("Pathfinding/Waypoints", goals.toArray(Pose2d[]::new));
    Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Stage", stage);
    Logger.recordOutput("Pathfinding/Reason", "");
    String result = stage.equals("FOLLOWING") ? "RUNNING" : "";
    Logger.recordOutput("Pathfinding/Result", result);
  }

  static void exit(String result, String reason) {
    Logger.recordOutput("Pathfinding/Stage", "EXIT");
    Logger.recordOutput("Pathfinding/Reason", reason);
    Logger.recordOutput("Pathfinding/Result", result);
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
    return "PathfindToPose";
  }
}
