// 用本场的原生栅格从实测位置规划，沿当前可用路线跟随并停车。
// 请求点始终不变。库选出的安全落点允许偏移，机构动作还要独立确认工位。
package frc.robot.commands.drive;

import com.pathplanner.lib.config.PathFollowerGains;
import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.path.PathPlannerPath.PathNode;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.pathplanning.PathPlannerBridge;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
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
  // 跟随器先收进 5 mm 再撤速，减速和定位更新后仍须连续 100 ms 保持在 1 cm 内。
  static final EndTolerance FOLLOWER_TOLERANCE = new EndTolerance(.005, Math.toRadians(1.5));
  private final Drive drive;
  private final PoseState state;
  private final FieldNavigationGrid grid;
  private final Pose2d goal;
  private final DoubleSupplier clock;
  private final PathPlannerBridge paths;
  private PathConstraints limits;
  private boolean configurationLocked;

  private BooleanSupplier permitted = () -> true;
  private BooleanSupplier manualOverride = () -> false;
  private String task = name();
  private String source = "AUTONOMOUS";
  private boolean previewing;
  private boolean succeeded;
  private PathFollower follower;
  private int searches;
  private int replans;

  public PathfindToPose(PathPlannerBridge paths, Pose2d goal, DoubleSupplier clock) {
    this.paths = paths;
    drive = paths.drive();
    state = paths.poseState();
    grid = paths.grid();
    this.goal = goal;
    this.clock = clock;
    limits = paths.limits();
  }

  public PathfindToPose withSpeedLimit(double metersPerSecond) {
    checkConfigurable();
    limits = paths.limitsAtSpeed(metersPerSecond);
    return this;
  }

  private void checkConfigurable() {
    if (configurationLocked) {
      throw new IllegalStateException("PathfindToPose already in use");
    }
  }

  public PathfindToPose logAs(String taskName, String source) {
    checkConfigurable();
    task = Objects.requireNonNull(taskName);
    this.source = Objects.requireNonNull(source);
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

  @Override
  public void run(Coroutine cycle) {
    succeeded = false;
    previewing = false;
    searches = 0;
    replans = 0;
    startTask("RUNNING");
    var gains = paths.followerGains();
    boolean validGoal =
        grid.contains(goal.getTranslation()) && Double.isFinite(goal.getRotation().getRadians());
    var start = state.getPose().getTranslation();
    if (!validGoal
        || gains.isEmpty()
        || !grid.isCellFree(start)
        || !Progress.stationary(state.getVelocity())) {
      exit("FAULT", "INVALID_START");
      return;
    }

    var finder = grid.pathfinder();
    finder.setStartPosition(start);
    finder.setGoalPosition(goal.getTranslation());
    var progress = new Progress(clock.getAsDouble());
    while (true) {
      if (manualOverride.getAsBoolean()) {
        exit("MANUAL_OVERRIDE", "DRIVER");
        return;
      }
      var pose = state.getPose();
      var position = pose.getTranslation();
      if (!safe(pose)) {
        exit("FAULT", "UNSAFE");
        return;
      }
      if (finder.isNewPathAvailable() && !updateRoute(position, gains.get())) {
        exit("FAULT", "NO_ROUTE");
        return;
      }

      var request = follower.calculate(pose, state.getVelocity(), finder, limits);
      var target = follower.targetPose();
      if (!Drive.finite(request)) {
        exit("FAULT", "INVALID_OUTPUT");
        return;
      }
      double now = clock.getAsDouble();
      if (progress.timedOut(now, pose, follower)) {
        exit("TIMEOUT", "NOT_SETTLED");
        return;
      }
      double stable = progress.stableSeconds(now, state, follower);
      String stage = follower.isFinished() ? "SETTLING" : "FOLLOWING";
      Logger.recordOutput("Pathfinding/Stage", stage);
      Logger.recordOutput("Pathfinding/TargetPose", target);
      Logger.recordOutput("Pathfinding/StableSeconds", stable);
      if (stable >= .10) {
        succeeded = true;
        exit("SUCCESS", "SETTLED");
        return;
      }
      drive.runVelocity(request);
      cycle.yield();
    }
  }

  private boolean safe(Pose2d pose) {
    return !RobotState.isEStopped()
        && permitted.getAsBoolean()
        && state.precise()
        && Drive.finite(state.getVelocity())
        && Double.isFinite(pose.getRotation().getRadians())
        && grid.contains(pose.getTranslation());
  }

  // 只消费原生更新。由 getPathUpdate 决定沿用当前路径、换路或报告无路。
  private boolean updateRoute(Translation2d position, PathFollowerGains gains) {
    var finder = grid.pathfinder();
    PathPlannerPath active = null;
    PathNode target = null;
    if (follower != null) {
      active = follower.path();
      target = follower.targetForReplan(position, finder);
    }
    long start = System.nanoTime();
    var route =
        finder.getPathUpdate(
            position, active, target, limits, goal.getRotation(), FOLLOWER_TOLERANCE);
    Logger.recordOutput("Performance/Pathfinding/SearchMs", (System.nanoTime() - start) * 1e-6);
    Logger.recordOutput("Pathfinding/SearchCount", ++searches);
    if (route == null) {
      return false;
    }
    if (route != active) {
      if (follower != null) {
        follower.stop();
        Logger.recordOutput("Pathfinding/Replans", ++replans);
      }
      follower = paths.newFollower(route, gains);
      var points =
          route.nodes().stream()
              .map(PathNode::waypoint)
              .map(point -> new Pose2d(point.position(), point.rotation()))
              .toArray(Pose2d[]::new);
      Logger.recordOutput("Pathfinding/Route", points);
      Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[] {points[points.length - 1]});
      Logger.recordOutput("Pathfinding/Ready", true);
    }
    return true;
  }

  // 只计算本趟行程的时限和实测停车时长，不发速、不选路、不触发动作。
  static final class Progress {
    private double lastAdvance;
    private double closest = Double.POSITIVE_INFINITY;
    private double bestAngle = Double.POSITIVE_INFINITY;
    private double deadline = Double.POSITIVE_INFINITY;
    private double stableSince = Double.NaN;
    private Pose2d parkedAt;

    Progress(double now) {
      lastAdvance = now;
    }

    boolean timedOut(double now, Pose2d pose, PathFollower active) {
      var node = active.targetNode();
      var target = active.targetPose();
      double remaining =
          pose.getTranslation().getDistance(target.getTranslation())
              + active.path().distanceToEnd(node.id());
      if (remaining < closest - .01) {
        closest = remaining;
        lastAdvance = now;
      }
      // 接近末端后，转向可以算进展，反复漂离或重搜不能延期。
      boolean last = active.path().outgoing(node.id()).isEmpty();
      if (last && remaining <= .10) {
        deadline = Math.min(deadline, now + 2);
        double angle = Math.abs(target.getRotation().minus(pose.getRotation()).getRadians());
        if (angle < bestAngle - Math.toRadians(1)) {
          bestAngle = angle;
          lastAdvance = now;
        }
      }
      return now - lastAdvance >= 2 || now >= deadline;
    }

    double stableSeconds(double now, PoseState state, PathFollower follower) {
      var goal = follower.targetPose();
      var speed = state.getVelocity();
      double angle = goal.getRotation().minus(state.getRotation()).getRadians();
      boolean willHold = Math.abs(angle - .10 * speed.omega) <= FOLLOWER_TOLERANCE.angleRadians();
      if (!follower.isFinished()
          || outside(state.getPose(), goal)
          || !stationary(speed)
          || !willHold) {
        parkedAt = null;
        return 0;
      }
      if (!goal.equals(parkedAt)) {
        parkedAt = goal;
        stableSince = now;
      }
      return now - stableSince;
    }

    static boolean stationary(ChassisVelocities speed) {
      return Math.hypot(speed.vx, speed.vy) <= .10 && Math.abs(speed.omega) <= .12;
    }

    private static boolean outside(Pose2d pose, Pose2d goal) {
      var error = pose.relativeTo(goal);
      return error.getTranslation().getNorm() > .01
          || Math.abs(error.getRotation().getRadians()) > FOLLOWER_TOLERANCE.angleRadians();
    }
  }

  public boolean succeeded() {
    return succeeded;
  }

  public void recordPreview() {
    if (!previewing) {
      startTask("");
      Logger.recordOutput("Pathfinding/Stage", "PREVIEW");
      previewing = true;
    }
  }

  private void startTask(String result) {
    configurationLocked = true;
    Logger.recordOutput("Pathfinding/Name", task);
    Logger.recordOutput("Pathfinding/Source", source);
    Logger.recordOutput("Pathfinding/GoalPose", goal);
    Logger.recordOutput("Pathfinding/TargetPose", goal);
    Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Waypoints", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Route", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Ready", false);
    Logger.recordOutput("Pathfinding/StableSeconds", 0.);
    Logger.recordOutput("Pathfinding/SearchCount", 0);
    Logger.recordOutput("Pathfinding/Replans", 0);
    Logger.recordOutput("Pathfinding/Passed", 0);
    Logger.recordOutput("Pathfinding/PassedId", "");
    Logger.recordOutput("Pathfinding/Node", "");
    Logger.recordOutput("Pathfinding/Reason", "");
    Logger.recordOutput("Pathfinding/Result", result);
  }

  public void clearPreview() {
    if (previewing) {
      previewing = false;
      Logger.recordOutput("Pathfinding/Stage", "INACTIVE");
      Logger.recordOutput("Pathfinding/Name", "");
      Logger.recordOutput("Pathfinding/Source", "");
      Logger.recordOutput("Pathfinding/GoalPose", Pose2d.ZERO);
      Logger.recordOutput("Pathfinding/TargetPose", Pose2d.ZERO);
    }
  }

  private void exit(String result, String reason) {
    Logger.recordOutput("Pathfinding/Stage", "EXIT");
    Logger.recordOutput("Pathfinding/Reason", reason);
    Logger.recordOutput("Pathfinding/Result", result);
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
