// 从当前实测位置搜索到单个目标，由原生跟随器控制绕障与交接。
// 目标被占时允许在附近可达点停稳。机构动作还要独立核对原工位。
package frc.robot.commands.drive;

import static frc.robot.commands.drive.PathfindingProgress.exit;
import static frc.robot.commands.drive.PathfindingProgress.recordGoals;
import static frc.robot.commands.drive.PathfindingProgress.routePoses;
import static frc.robot.commands.drive.PathfindingProgress.stationary;
import static frc.robot.pathplanning.PathPlannerBridge.FOLLOWER_TOLERANCE;

import com.pathplanner.lib.config.PathFollowerGains;
import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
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

public final class PathfindToPose implements Command {
  private final PathPlannerBridge paths;
  private final Drive drive;
  private final PoseState state;
  private final FieldNavigationGrid grid;
  private final Pose2d goal;
  private final DoubleSupplier clock;

  private PathConstraints constraints;
  private BooleanSupplier permitted = () -> true;
  private BooleanSupplier manualOverride = () -> false;
  private String task = name();
  private boolean configurationLocked;
  private boolean previewing;
  private boolean succeeded;
  private PathFollower follower;

  public PathfindToPose(PathPlannerBridge paths, Pose2d goal, DoubleSupplier clock) {
    this.paths = paths;
    drive = paths.drive();
    state = paths.poseState();
    grid = paths.grid();
    constraints = paths.pathConstraints();
    this.goal = goal;
    this.clock = clock;
  }

  public PathfindToPose withPathConstraints(PathConstraints requested) {
    checkConfigurable();
    constraints = constraints.min(requested);
    return this;
  }

  public PathfindToPose logAs(String taskName) {
    checkConfigurable();
    task = Objects.requireNonNull(taskName);
    return this;
  }

  public PathfindToPose onlyWhile(BooleanSupplier condition) {
    checkConfigurable();
    permitted = Objects.requireNonNull(condition);
    return this;
  }

  public PathfindToPose withManualOverride(BooleanSupplier override) {
    checkConfigurable();
    manualOverride = Objects.requireNonNull(override);
    return this;
  }

  private void checkConfigurable() {
    if (configurationLocked) {
      throw new IllegalStateException("PathfindToPose already in use");
    }
  }

  @Override
  public void run(Coroutine cycle) {
    succeeded = false;
    previewing = false;
    configurationLocked = true;
    recordGoals(task, List.of(goal), "RUNNING");
    var gains = paths.followerGains();
    var start = state.getPose().getTranslation();
    boolean validGoal =
        grid.contains(goal.getTranslation()) && Double.isFinite(goal.getRotation().getRadians());
    boolean canStart = grid.isCellFree(start) && stationary(state.getVelocity());
    if (!validGoal || !canStart || gains.isEmpty()) {
      exit("FAULT", "INVALID_START");
      return;
    }

    var finder = grid.pathfinder();
    finder.setStartPosition(start);
    finder.setGoalPosition(goal.getTranslation());
    var progress = new PathfindingProgress(state, clock.getAsDouble());
    while (true) {
      if (manualOverride.getAsBoolean()) {
        exit("MANUAL_OVERRIDE", "DRIVER");
        return;
      }
      var pose = state.getPose();
      if (!permitted.getAsBoolean() || !progress.canDrive(grid)) {
        exit("FAULT", "UNSAFE");
        return;
      }
      if (finder.isNewPathAvailable() && !updateRoute(pose.getTranslation(), gains.get())) {
        exit("FAULT", "NO_ROUTE");
        return;
      }

      var request = follower.calculate(pose, state.getVelocity(), finder, constraints);
      if (!Drive.finite(request)) {
        exit("FAULT", "INVALID_OUTPUT");
        return;
      }
      double now = clock.getAsDouble();
      progress.update(follower, now);
      if (progress.timedOut(now)) {
        exit("TIMEOUT", "NOT_SETTLED");
        return;
      }
      if (progress.settled(now)) {
        succeeded = true;
        exit("SUCCESS", "SETTLED");
        return;
      }
      drive.runVelocity(request);
      cycle.yield();
    }
  }

  // 地图变化时传入正在跟随的路线，是否换路由原生搜索器决定。
  private boolean updateRoute(Translation2d position, PathFollowerGains gains) {
    var finder = grid.pathfinder();
    PathPlannerPath active = null;
    PathNode target = null;
    if (follower != null) {
      active = follower.path();
      target = follower.targetForReplan(position, finder);
    }
    var route =
        finder.getPathUpdate(
            position, active, target, constraints, goal.getRotation(), FOLLOWER_TOLERANCE);
    if (route == null) {
      return false;
    }
    if (route == active) {
      return true;
    }
    if (follower != null) {
      follower.stop();
    }
    follower = paths.newFollower(route, gains);
    var points = routePoses(route);
    Logger.recordOutput("Pathfinding/Route", points);
    Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[] {points[points.length - 1]});
    return true;
  }

  public boolean succeeded() {
    return succeeded;
  }

  public void recordPreview() {
    if (!previewing) {
      configurationLocked = true;
      previewing = true;
      recordGoals(task, List.of(goal), "");
      Logger.recordOutput("Pathfinding/Stage", "PREVIEW");
    }
  }

  public void clearPreview() {
    if (previewing) {
      previewing = false;
      PathfindingProgress.clearPreview();
    }
  }

  @Override
  public void onCancel() {
    succeeded = false;
    exit("CANCELLED", "CANCELLED");
  }

  @Override
  public void onExit() {
    drive.stop();
    if (follower != null) {
      follower.stop();
      follower = null;
    }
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
