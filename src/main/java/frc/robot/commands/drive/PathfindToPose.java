// Auto 和 Back 都从实测起点搜索一次。只有 Back 接受驾驶员在途中接管。
// 交付可用轨迹的当拍开始跟随，等待、取消和定位失效时停车。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.execution.ExecutionLog.recordExit;

import frc.robot.PathfindingAssembly;
import frc.robot.controls.DriverControls;
import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.planner.RoutePlanner.Poll;
import frc.robot.pathplanning.planner.RoutePlanner.Ready;
import frc.robot.pathplanning.planner.RoutePlanner.Signal;
import frc.robot.pathplanning.planner.TrajectorySegment;
import java.util.List;
import java.util.Set;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;

public final class PathfindToPose implements Command {
  private final PathfindingAssembly robot;
  private final Pose2d target;
  private final DriverControls controls;
  private final MotionChecks checks;
  private final ExecutionLog log;
  private final boolean validTarget;
  private boolean practiceOnly;
  // 每次恢复读一次时钟，等路和跟随共用当拍时间。
  private double now;

  public PathfindToPose(PathfindingAssembly robot, String name, Pose2d target) {
    this(robot, name, target, null);
  }

  public PathfindToPose(
      PathfindingAssembly robot, String name, Pose2d target, DriverControls controls) {
    this.robot = robot;
    this.target = target;
    this.controls = controls;
    checks = new MotionChecks(robot.planner().map(), null);
    validTarget = checks.validTarget(target);
    log = new ExecutionLog(name, target, List.of(), controls != null);
  }

  @Override
  public void run(Coroutine cycle) {
    boolean ready = canStart();
    log.recordStart(ready);

    if (!ready) {
      return;
    }

    now = robot.clock().getAsDouble();
    var config = robot.planner().config();
    double deadline = now + config.budgetSeconds();
    var route = awaitRoute(cycle, deadline);

    if (route == null) {
      return;
    }

    // 单点轨迹交付的当拍就能发速。
    var state = robot.poseState();
    var follower = new GatedTrajectoryFollower(route, config, config.kpXy(), config.kpHeading());
    log.recordFeedback(config.kpXy(), config.kpHeading());

    while (true) {
      var pose = state.getPose();
      var measured = state.getVelocity();
      var step = follower.step(now, pose, measured);
      log.recordReference(step);

      if (!checks.advanceReference(pose, measured, step)) {
        return;
      }
      if (step.status() == Status.SUCCESS) {
        recordExit("SUCCESS");
        return;
      }

      robot.drive().runVelocity(step.fieldRelativeVelocity().toRobotRelative(pose.getRotation()));
      cycle.yield();

      if (!checkMotion(deadline)) {
        return;
      }
    }
  }

  private TrajectorySegment awaitRoute(Coroutine cycle, double deadline) {
    var state = robot.poseState();
    var planner = robot.planner();
    var start = state.getPose();
    planner.start(start, target);
    log.recordPlanning(start);
    double waitUntil = checks.beginSegment(start, now, deadline);
    Poll result = Signal.WAITING;

    while (result == Signal.WAITING) {
      robot.drive().stop();
      cycle.yield();

      if (!checkMotion(waitUntil)) {
        return null;
      }

      result = planner.poll(state.getPose(), state.getVelocity());
    }

    if (!(result instanceof Ready(var route))) {
      recordExit("FAULT");
      return null;
    }

    Logger.recordOutput("Pathfinding/Trajectory", route.poses());
    return route;
  }

  private boolean canStart() {
    var state = robot.poseState();
    return validTarget
        && (controls == null || !controls.manualOverride())
        && DriveCommands.canNavigate(robot, practiceOnly)
        && checks.startClear(state.getPose(), state.getVelocity());
  }

  private boolean checkMotion(double deadline) {
    now = robot.clock().getAsDouble();

    if (controls != null && controls.manualOverride()) {
      recordExit("MANUAL_OVERRIDE");
      return false;
    }

    var state = robot.poseState();
    return checks.advanceMotion(
        DriveCommands.canNavigate(robot, practiceOnly),
        state.getPose(),
        state.getVelocity(),
        now,
        deadline);
  }

  @Override
  public void onExit() {
    robot.drive().stop();
    robot.planner().cancel();
  }

  @Override
  public void onCancel() {
    recordExit("CANCELLED");
  }

  public void requirePracticeStation() {
    practiceOnly = true;
  }

  public boolean preview() {
    boolean ready = canStart();
    log.recordPreview(ready);
    return ready;
  }

  public void clearPreview() {
    log.clearPreview();
  }

  @Override
  public String name() {
    return "PathfindToPose";
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(robot.drive());
  }
}
