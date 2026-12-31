// 三种路径命令共用起步检查、运行许可、实测停车和退出清理。
// 具体命令调用原生运动，按各自的到达凭据选择要确认的停车位姿。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.PathPlannerBridge.FOLLOWER_TOLERANCE;

import com.pathplanner.lib.commandsv3.PathPlannerCommands;
import com.pathplanner.lib.controllers.MotionResult;
import com.pathplanner.lib.path.PathConstraints;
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
import org.wpilib.command3.Coroutine.ForkResult;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

abstract class NavigationCommand implements Command {
  final PathPlannerBridge paths;
  final List<Pose2d> poses;
  private final PoseState state;
  private final DoubleSupplier clock;
  PathConstraints constraints;
  BooleanSupplier permitted = () -> true;
  String task = name();
  private boolean active;
  private boolean stalled;
  private boolean succeeded;
  private boolean previewing;
  private boolean configurationLocked;

  NavigationCommand(PathPlannerBridge paths, List<Pose2d> poses, DoubleSupplier clock) {
    if (poses.isEmpty()) {
      throw new IllegalArgumentException("At least one waypoint is required");
    }
    this.paths = paths;
    this.poses = List.copyOf(poses);
    this.clock = clock;
    state = paths.poseState();
    constraints = paths.pathConstraints();
  }

  final void checkConfigurable() {
    if (configurationLocked) {
      throw new IllegalStateException(name() + " already in use");
    }
  }

  @Override
  public final void run(Coroutine cycle) {
    active = true;
    stalled = false;
    succeeded = false;
    previewing = false;
    configurationLocked = true;
    recordGoals(task, poses, "FOLLOWING");

    var grid = paths.grid();
    var gains = paths.readFollowerGains();
    if (!grid.ready()) {
      exit("FAULT", "MAP_UNAVAILABLE");
      return;
    }
    for (var pose : poses) {
      if (!validGoal(pose)) {
        exit("FAULT", "INVALID_GOAL");
        return;
      }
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

    navigate(cycle, paths.createCommands(gains.get(), this::allowed));
  }

  // 单点被占时允许原生搜索器另选邻格。点列还要逐点检查净空。
  boolean validGoal(Pose2d goal) {
    return paths.grid().contains(goal.getTranslation())
        && Double.isFinite(goal.getRotation().getRadians());
  }

  abstract void navigate(Coroutine cycle, PathPlannerCommands commands);

  // 运行中许可可能变化。原生子命令在外层退出后发出的轮组请求也必须拦下。
  boolean allowed() {
    if (!active || !permitted.getAsBoolean()) {
      return false;
    }

    var pose = state.getPose();
    boolean localized = state.precise() && Double.isFinite(pose.getRotation().getRadians());
    boolean healthy = !RobotState.isEStopped() && Drive.finite(state.getVelocity());
    return healthy && localized && paths.grid().contains(pose.getTranslation());
  }

  final ForkResult awaitMotion(Coroutine cycle, Command motion, String label) {
    var still = new Debouncer(2);
    BooleanSupplier interrupted =
        () -> {
          stalled = still.calculate(stationary(state.getVelocity()));
          return stalled || !allowed();
        };
    return cycle.await(motion.until(interrupted).named(label));
  }

  final boolean stopIfStalled() {
    if (stalled) {
      exit("TIMEOUT", "STALLED");
    }
    return stalled;
  }

  // 两种寻路命令按本次回调判断能否到达。调度请求被接受不代表有路。
  static boolean reached(MotionResult result) {
    if (result == null) {
      exit("FAULT", "NOT_STARTED");
      return false;
    }
    if (result.status() != MotionResult.Status.REACHED) {
      exit("FAULT", result.status().name());
      return false;
    }
    return true;
  }

  private static boolean stationary(ChassisVelocities speed) {
    return Math.hypot(speed.vx, speed.vy) <= .10 && Math.abs(speed.omega) <= .12;
  }

  // 原生停车只发零速。用实测位置、速度和航向确认车确实停住。
  final void awaitStop(Coroutine cycle, Pose2d goal) {
    Logger.recordOutput("Pathfinding/Stage", "SETTLING");
    double deadline = clock.getAsDouble() + 2;
    double stableSince = Double.NaN;
    while (allowed()) {
      double now = clock.getAsDouble();
      if (now >= deadline) {
        exit("TIMEOUT", "NOT_SETTLED");
        return;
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
        succeeded = true;
        return;
      }
      cycle.yield();
    }
    exit("FAULT", "UNSAFE");
  }

  public boolean succeeded() {
    return succeeded;
  }

  private static void recordGoals(String task, List<Pose2d> goals, String stage) {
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
}
