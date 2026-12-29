// 一次绑定底盘、定位和规划器，按目标创建独占该底盘的命令。
// 两种寻路在当前命令的协程中等路和跟随。候选在调度前采集，退出由命令负责通知。
package frc.robot.pathplanning;

import static frc.robot.Constants.LOOP_PERIOD_SECONDS;
import static frc.robot.pathplanning.execution.ExecutionLog.recordExit;
import static frc.robot.pathplanning.input.TrajectoryConfig.BUDGET_SECONDS;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_STABLE_SECONDS;

import frc.robot.pathplanning.commands.DirectDriveAlongLine;
import frc.robot.pathplanning.commands.DirectDriveToPose;
import frc.robot.pathplanning.commands.PathfindThroughPoses;
import frc.robot.pathplanning.commands.PathfindToPose;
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
import java.util.function.BiPredicate;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.IntConsumer;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class Navigator {
  private final Drive drive;
  private final PoseState state;
  private final Field field;
  private final RoutePlanner planner;
  private final DoubleSupplier clock;
  private final PoseController controller = new PoseController(LOOP_PERIOD_SECONDS);
  public final Set<Mechanism> requirements;

  public Navigator(
      Drive drive, PoseState state, Field field, RoutePlanner planner, DoubleSupplier clock) {
    this.drive = drive;
    this.state = state;
    this.field = field;
    this.planner = planner;
    this.clock = clock;
    requirements = Set.of(drive);
  }

  /** 已知净空时直接对位，到位后持续保持。 */
  public DirectDriveToPose directDriveToPose(Pose2d goal) {
    return new DirectDriveToPose(drive, state, goal, clock, field);
  }

  /** 在已知净空区域沿目标轴纠偏，调用方用 withDriverInput 提供进退输入。 */
  public DirectDriveAlongLine directDriveAlongLine(Pose2d target) {
    return new DirectDriveAlongLine(drive, state, target, clock);
  }

  /** 从启动时的实测位置寻路，到达目标并停稳后结束。 */
  public PathfindToPose pathfindToPose(Pose2d goal) {
    return new PathfindToPose(this, goal);
  }

  /** 依次接齐所有门，再沿整条时间轨迹通过，最后一门停车。 */
  public PathfindThroughPoses pathfindThroughPoses(List<Point> points) {
    return new PathfindThroughPoses(this, points);
  }

  // 只用合成直线预热建轨与速度计算，不提交搜索或运动请求。
  public void warmUp() {
    var route = planner.warmUp();
    var follower = new GatedTrajectoryFollower(route, controller);
    follower.step(0, Pose2d.ZERO, new ChassisVelocities());
  }

  public void readInputs() {
    var inputs = planner.pollInputs();
    Logger.processInputs("Pathfinding/Inputs", inputs);
  }

  /** 由占用底盘的命令在 onExit 调用。取消后协程不会再恢复。 */
  public void stop() {
    drive.stop();
    planner.cancel();
  }

  public boolean runTo(
      Coroutine cycle, Pose2d goal, BooleanSupplier permitted, BooleanSupplier manualOverride) {
    var checks = new MotionChecks(planner.map(), null);
    var start = state.getPose();
    var measured = state.getVelocity();
    boolean ready =
        controller.start()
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

  public boolean runThrough(
      Coroutine cycle,
      List<Point> points,
      BooleanSupplier permitted,
      BiPredicate<Translation2d, Translation2d> extraClearance,
      IntConsumer gatePassed) {
    Objects.requireNonNull(gatePassed);
    var checks = new MotionChecks(planner.map(), extraClearance);
    var start = state.getPose();
    var measured = state.getVelocity();
    boolean ready =
        controller.start() && canNavigate(permitted) && checks.canStart(start, measured, points);
    ExecutionLog.recordReady(ready);

    if (!ready) {
      return false;
    }

    double now = clock.getAsDouble();
    planner.startPathSearch(start, points, checks::canTraverse);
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
    double deadline = started + BUDGET_SECONDS;

    // 只有单目标没有门序。门序命令未配置通知时仍会传入空操作。
    boolean throughGates = gatePassed != null;
    GatedTrajectoryFollower follower = null;

    while (true) {
      if (follower == null) {
        drive.stop();
      }
      cycle.yield();

      // 每次恢复先检查本拍许可和实测，再处理候选或发速。多圈交轨后也走这里。
      double now = clock.getAsDouble();

      if (manualOverride.getAsBoolean()) {
        recordExit("MANUAL_OVERRIDE");
        return false;
      }

      var pose = state.getPose();
      var measured = state.getVelocity();
      boolean available = canNavigate(permitted);
      double limit = follower == null ? waitUntil : deadline;

      if (!checks.advanceMotion(available, pose, measured, now, limit)) {
        return false;
      }

      if (follower == null) {
        var result = planner.advancePlanning(pose, measured);

        if (result == PlanningStatus.IN_PROGRESS) {
          continue;
        }
        if (!(result instanceof TrajectorySegment route)) {
          recordExit("FAULT");
          return false;
        }

        // 门序还要预留末门的持稳时间。单门也属于门序。
        if (throughGates && now + route.duration() + SETTLE_STABLE_SECONDS > deadline) {
          recordExit("TIMEOUT");
          return false;
        }

        Logger.recordOutput("Pathfinding/Trajectory", route.poses());
        follower = new GatedTrajectoryFollower(route, controller);

        if (route.multiTurn()) {
          continue;
        }
      }

      var step = follower.step(now, pose, measured);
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
