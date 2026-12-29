// 单点和门序命令共用的寻路流程，在占用底盘的命令协程里等路、跟随并发速。
// 每次调度重新取实测起点，检查器、时限和跟随器只属于这一趟。
package frc.robot.pathplanning.commands;

import static frc.robot.pathplanning.execution.ExecutionLog.recordExit;

import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.follower.PoseController;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.planner.RoutePlanner;
import frc.robot.pathplanning.planner.RoutePlanner.PlanningStatus;
import frc.robot.pathplanning.planner.TrajectorySegment;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.IntConsumer;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;

public final class BasePathfinding {
  private final Drive drive;
  private final PoseState state;
  private final RoutePlanner planner;
  private final DoubleSupplier clock;
  private final PoseController controller;
  final Set<Mechanism> requirements;

  public BasePathfinding(
      Drive drive,
      PoseState state,
      RoutePlanner planner,
      DoubleSupplier clock,
      PoseController controller) {
    this.drive = drive;
    this.state = state;
    this.planner = planner;
    this.clock = clock;
    this.controller = controller;
    requirements = Set.of(drive);
  }

  /** 命令退出和容器关闭时立即停车并清理搜索。取消后协程不会再恢复。 */
  public void stop() {
    drive.stop();
    planner.cancel();
  }

  boolean runTo(
      Coroutine cycle, Pose2d goal, BooleanSupplier permitted, BooleanSupplier manualOverride) {
    var checks = new MotionChecks(planner.map());
    var start = state.getPose();
    var measured = state.getVelocity();
    boolean ready =
        controller.start(1)
            && !manualOverride.getAsBoolean()
            && canNavigate(permitted)
            && checks.canStart(start, measured, goal);
    ExecutionLog.recordReady(ready);

    if (!ready) {
      return false;
    }

    double now = clock.getAsDouble();
    planner.startPathSearch(start, goal);
    return follow(cycle, checks, now, permitted, manualOverride, null);
  }

  boolean runThrough(
      Coroutine cycle, List<Point> points, BooleanSupplier permitted, IntConsumer gatePassed) {
    Objects.requireNonNull(gatePassed);
    var checks = new MotionChecks(planner.map());
    var start = state.getPose();
    var measured = state.getVelocity();
    boolean ready =
        controller.start(points.size())
            && canNavigate(permitted)
            && checks.canStart(start, measured, points);
    ExecutionLog.recordReady(ready);

    if (!ready) {
      return false;
    }

    double now = clock.getAsDouble();
    planner.startPathSearch(start, points);
    return follow(cycle, checks, now, permitted, () -> false, gatePassed);
  }

  private boolean canNavigate(BooleanSupplier permitted) {
    return !RobotState.isEStopped() && state.precise() && permitted.getAsBoolean();
  }

  private boolean follow(
      Coroutine cycle,
      MotionChecks checks,
      double started,
      BooleanSupplier permitted,
      BooleanSupplier manualOverride,
      IntConsumer gatePassed) {
    var start = state.getPose();
    ExecutionLog.recordPlanning(start);
    double waitUntil = checks.beginPlanning(start, started);

    // 只有单目标没有门序。门序命令未配置通知时仍会传入空操作。
    boolean throughGates = gatePassed != null;
    GatedTrajectoryFollower follower = null;

    while (true) {
      if (follower == null) {
        drive.stop();
      }
      cycle.yield();

      // 每次恢复先检查本拍许可和实测，再处理候选或发速。多点交轨后也走这里。
      double now = clock.getAsDouble();

      if (manualOverride.getAsBoolean()) {
        recordExit("MANUAL_OVERRIDE");
        return false;
      }

      var pose = state.getPose();
      var measured = state.getVelocity();
      boolean available = canNavigate(permitted);
      if (!checks.advanceMotion(available, pose, measured)) {
        return false;
      }

      if (follower == null) {
        if (now >= waitUntil) {
          recordExit("TIMEOUT");
          return false;
        }

        var result = planner.advancePlanning(pose, measured);

        if (result == PlanningStatus.IN_PROGRESS) {
          continue;
        }
        if (!(result instanceof TrajectorySegment route)) {
          recordExit("FAULT");
          return false;
        }

        Logger.recordOutput("Pathfinding/Trajectory", route.poses());
        follower = new GatedTrajectoryFollower(route, controller);

        if (throughGates) {
          continue;
        }
      }

      // 只把控制反馈对齐到本拍。进度、放行和安全检查仍看原始定位。
      var feedbackPose = pose;
      if (throughGates) {
        feedbackPose = state.predict(0).orElse(pose);
      }
      var step = follower.step(now, pose, measured, feedbackPose);
      ExecutionLog.recordReference(step);

      if (!checks.advanceReference(pose, measured, step)) {
        return false;
      }

      var gate = step.passedGate();

      if (throughGates && gate != null) {
        Logger.recordOutput("Pathfinding/Passed", gate.number());
        gatePassed.accept(gate.number());
      }
      if (step.status() == Status.SUCCESS) {
        recordExit("SUCCESS");
        return true;
      }

      var robotVelocity = step.fieldRelativeVelocity().toRobotRelative(pose.getRotation());
      drive.runVelocity(robotVelocity);
    }
  }
}
