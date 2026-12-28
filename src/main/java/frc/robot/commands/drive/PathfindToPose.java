// Auto 和 Back 都从实测起点搜索一次。只有 Back 接受驾驶员在途中接管。
// 交付可用轨迹的当拍开始跟随，等待、取消和定位失效时停车。
package frc.robot.commands.drive;

import static frc.robot.Constants.LOOP_PERIOD_SECONDS;
import static frc.robot.pathplanning.execution.ExecutionLog.recordExit;
import static frc.robot.pathplanning.input.TrajectoryConfig.BUDGET_SECONDS;

import frc.robot.PathfindingAssembly;
import frc.robot.controls.DriverControls;
import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.follower.PoseController;
import frc.robot.pathplanning.planner.RoutePlanner.Poll;
import frc.robot.pathplanning.planner.RoutePlanner.Ready;
import frc.robot.pathplanning.planner.RoutePlanner.Signal;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;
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
  public final ExecutionLog log;
  private final BooleanSupplier permitted;
  // 每次恢复读一次时钟，等路和跟随共用当拍时间。
  private double now;

  public PathfindToPose(
      PathfindingAssembly robot, String name, Pose2d target, BooleanSupplier permitted) {
    this(robot, name, target, permitted, null);
  }

  public PathfindToPose(
      PathfindingAssembly robot,
      String name,
      Pose2d target,
      BooleanSupplier permitted,
      DriverControls controls) {
    this.robot = robot;
    this.target = target;
    this.controls = controls;
    checks = new MotionChecks(robot.planner().map(), null);
    this.permitted = permitted;
    log = new ExecutionLog(name, target, List.of(), controls != null);
  }

  @Override
  public void run(Coroutine cycle) {
    var state = robot.poseState();
    boolean ready =
        (controls == null || !controls.manualOverride())
            && DriveCommands.canNavigate(robot, permitted)
            && checks.canStart(state.getPose(), state.getVelocity(), target);
    log.recordStart(ready);

    if (!ready) {
      return;
    }

    now = robot.clock().getAsDouble();
    double deadline = now + BUDGET_SECONDS;
    var planner = robot.planner();
    var start = state.getPose();
    planner.start(start, target);
    log.recordPlanning(start);
    double waitUntil = checks.beginSegment(start, now, deadline);
    Poll result;

    do {
      robot.drive().stop();
      cycle.yield();

      if (!checkMotion(waitUntil)) {
        return;
      }

      result = planner.poll(state.getPose(), state.getVelocity());
    } while (result == Signal.WAITING);

    if (!(result instanceof Ready(var route))) {
      recordExit("FAULT");
      return;
    }

    Logger.recordOutput("Pathfinding/Trajectory", route.poses());

    // 单点轨迹交付的当拍就能发速。
    var controller = new PoseController(LOOP_PERIOD_SECONDS);
    var follower = new GatedTrajectoryFollower(route, controller);
    controller.recordFeedback();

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

      var robotVelocity = step.fieldRelativeVelocity().toRobotRelative(pose.getRotation());
      robot.drive().runVelocity(robotVelocity);
      cycle.yield();

      if (!checkMotion(deadline)) {
        return;
      }
    }
  }

  private boolean checkMotion(double deadline) {
    now = robot.clock().getAsDouble();

    if (controls != null && controls.manualOverride()) {
      recordExit("MANUAL_OVERRIDE");
      return false;
    }

    var state = robot.poseState();
    boolean available = DriveCommands.canNavigate(robot, permitted);
    return checks.advanceMotion(available, state.getPose(), state.getVelocity(), now, deadline);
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

  @Override
  public String name() {
    return "PathfindToPose";
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(robot.drive());
  }
}
