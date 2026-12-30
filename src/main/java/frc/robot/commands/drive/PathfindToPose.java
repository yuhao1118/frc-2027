// 从当前实测位置搜索到单个目标，由原生跟随器控制绕障与交接。
// 目标被占时允许在附近可达点停稳。机构动作还要独立核对原工位。
package frc.robot.commands.drive;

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
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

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
    double closest = Double.POSITIVE_INFINITY;
    double deadline = clock.getAsDouble() + 2;
    double stableSince = Double.NaN;
    boolean parking = false;
    Pose2d parkedAt = null;
    while (true) {
      if (manualOverride.getAsBoolean()) {
        exit("MANUAL_OVERRIDE", "DRIVER");
        return;
      }
      var pose = state.getPose();
      if (!permitted.getAsBoolean() || !canDrive(state, grid)) {
        exit("FAULT", "UNSAFE");
        return;
      }
      if (finder.isNewPathAvailable() && !updateRoute(pose.getTranslation(), gains.get())) {
        exit("FAULT", "NO_ROUTE");
        return;
      }

      var speed = state.getVelocity();
      boolean wasFinished = follower.isFinished();
      var request = follower.calculate(pose, speed, finder, constraints);
      if (!Drive.finite(request)) {
        exit("FAULT", "INVALID_OUTPUT");
        return;
      }
      double now = clock.getAsDouble();
      var target = follower.targetPose();
      var error = target.relativeTo(pose);
      Logger.recordOutput("Pathfinding/TargetPose", target);
      if (!wasFinished && follower.isFinished()) {
        Logger.recordOutput("Pathfinding/Stage", "SETTLING");
      }

      // 第一次进入末点 10 cm 后，转向、漂移和换路都不再延长停车期限。
      if (!parking) {
        var id = follower.targetNode().id();
        var path = follower.path();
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

      if (!follower.isFinished() || !parked(error, speed)) {
        parkedAt = null;
      } else if (!target.equals(parkedAt)) {
        parkedAt = target;
        stableSince = now;
      } else if (now - stableSince >= .10) {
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
    var points =
        route.nodes().stream()
            .map(PathNode::waypoint)
            .map(point -> new Pose2d(point.position(), point.rotation()))
            .toArray(Pose2d[]::new);
    Logger.recordOutput("Pathfinding/Stage", "FOLLOWING");
    Logger.recordOutput("Pathfinding/Route", points);
    Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[] {points[points.length - 1]});
    return true;
  }

  static boolean canDrive(PoseState state, FieldNavigationGrid grid) {
    var pose = state.getPose();
    boolean validPose = state.precise() && Double.isFinite(pose.getRotation().getRadians());
    boolean validMotion = validPose && Drive.finite(state.getVelocity());
    return validMotion && grid.contains(pose.getTranslation()) && !RobotState.isEStopped();
  }

  static boolean stationary(ChassisVelocities speed) {
    return Math.hypot(speed.vx, speed.vy) <= .10 && Math.abs(speed.omega) <= .12;
  }

  // 原生跟随器结束后不再纠偏，按车速确认接下来 100 ms 仍能保持朝向。
  static boolean parked(Pose2d error, ChassisVelocities speed) {
    double angle = error.getRotation().getRadians();
    double limit = FOLLOWER_TOLERANCE.angleRadians();
    boolean aligned = Math.abs(angle) <= limit && Math.abs(angle - .10 * speed.omega) <= limit;
    return aligned && error.getTranslation().getNorm() <= .01 && stationary(speed);
  }

  public boolean succeeded() {
    return succeeded;
  }

  // 驾驶站切换目标时，同一块看板不能留着上一趟的路线或交接结果。
  static void recordGoals(String task, List<Pose2d> goals, String result) {
    Logger.recordOutput("Pathfinding/Name", task);
    var goal = goals.isEmpty() ? Pose2d.ZERO : goals.getLast();
    var target = goals.isEmpty() ? Pose2d.ZERO : goals.getFirst();
    Logger.recordOutput("Pathfinding/GoalPose", goal);
    Logger.recordOutput("Pathfinding/TargetPose", target);
    Logger.recordOutput("Pathfinding/Waypoints", goals.toArray(Pose2d[]::new));
    if (goals.isEmpty()) {
      return;
    }
    Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Route", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Passed", 0);
    Logger.recordOutput("Pathfinding/Node", "");
    Logger.recordOutput("Pathfinding/Reason", "");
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
      recordGoals(task, List.of(goal), "");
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
