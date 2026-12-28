// 从实测起点逐段行驶。停车门通过后从当前车位继续，全程只用一份时间预算。
// 实际通过且方向、净空都合格后，才向 OpMode 交付一次全程门号。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.execution.ExecutionLog.recordExit;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_STABLE_SECONDS;

import frc.robot.PathfindingAssembly;
import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.planner.RoutePlanner.Poll;
import frc.robot.pathplanning.planner.RoutePlanner.Ready;
import frc.robot.pathplanning.planner.RoutePlanner.Signal;
import frc.robot.pathplanning.planner.TrajectorySegment;
import java.util.List;
import java.util.Set;
import java.util.function.BiPredicate;
import java.util.function.IntConsumer;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

public final class PathfindThroughPoses implements Command {
  private final PathfindingAssembly robot;
  private final List<Point> waypoints;
  private final MotionChecks checks;
  private final ExecutionLog log;
  private final boolean validWaypoints;
  private boolean practiceOnly;
  // 每次恢复读一次时钟，等路和跟随共用当拍时间。
  private double now;
  private double kpXy;
  private double kpHeading;
  private IntConsumer gateListener = number -> {};

  public PathfindThroughPoses(
      PathfindingAssembly robot,
      String name,
      List<Point> waypoints,
      BiPredicate<Translation2d, Translation2d> extraClearance) {
    this.robot = robot;
    this.waypoints = waypoints;
    checks = new MotionChecks(robot.planner().map(), extraClearance);
    validWaypoints = checks.validWaypoints(waypoints);

    var target = waypoints.isEmpty() ? Pose2d.ZERO : waypoints.getLast().pose();
    log = new ExecutionLog(name, target, waypoints, false);
    var config = robot.planner().config();
    setFeedback(config.kpXy(), config.kpHeading());
  }

  @Override
  public void run(Coroutine cycle) {
    boolean ready =
        canStart()
            && kpXy > 0
            && kpHeading > 0
            && Double.isFinite(kpXy)
            && Double.isFinite(kpHeading);
    log.recordStart(ready);

    if (!ready) {
      return;
    }

    now = robot.clock().getAsDouble();
    double deadline = now + robot.planner().config().budgetSeconds();
    int stoppedAt = 0;

    while (stoppedAt < waypoints.size()) {
      var route = awaitSegment(cycle, stoppedAt, deadline);

      if (route == null) {
        return;
      }

      // 多圈段刚做完组合轮速预检，下一拍开始跟随。
      if (route.multiTurn()) {
        cycle.yield();

        if (!checkMotion(deadline)) {
          return;
        }
      }

      if (!follow(cycle, route, deadline)) {
        return;
      }

      stoppedAt = route.stopNumber();
    }

    recordExit("SUCCESS");
  }

  private TrajectorySegment awaitSegment(Coroutine cycle, int stoppedAt, double deadline) {
    var state = robot.poseState();
    var planner = robot.planner();
    var start = state.getPose();
    planner.start(start, waypoints, stoppedAt, checks::canTraverse);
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
    if (now + route.duration() + SETTLE_STABLE_SECONDS > deadline) {
      recordExit("TIMEOUT");
      return null;
    }

    Logger.recordOutput("Pathfinding/Trajectory", route.poses());
    return route;
  }

  private boolean follow(Coroutine cycle, TrajectorySegment route, double deadline) {
    var state = robot.poseState();
    var follower = new GatedTrajectoryFollower(route, robot.planner().config(), kpXy, kpHeading);
    log.recordFeedback(kpXy, kpHeading);

    while (true) {
      var pose = state.getPose();
      var measured = state.getVelocity();
      var step = follower.step(now, pose, measured);
      log.recordReference(step);

      if (!checks.advanceReference(pose, measured, step)) {
        return false;
      }

      var gate = step.passedGate();

      if (gate != null) {
        Logger.recordOutput("Pathfinding/Passed", gate.number());
        gateListener.accept(gate.number());
      }
      if (step.status() == Status.SUCCESS) {
        return true;
      }

      robot.drive().runVelocity(step.fieldRelativeVelocity().toRobotRelative(pose.getRotation()));
      cycle.yield();

      if (!checkMotion(deadline)) {
        return false;
      }
    }
  }

  private boolean canStart() {
    var state = robot.poseState();
    return validWaypoints
        && DriveCommands.canNavigate(robot, practiceOnly)
        && checks.startClear(state.getPose(), state.getVelocity());
  }

  private boolean checkMotion(double deadline) {
    now = robot.clock().getAsDouble();

    var state = robot.poseState();
    return checks.advanceMotion(
        DriveCommands.canNavigate(robot, practiceOnly),
        state.getPose(),
        state.getVelocity(),
        now,
        deadline);
  }

  /** 启动前选取本趟反馈，途中停车重建轨迹仍用同一对值。 */
  public void setFeedback(double kpXy, double kpHeading) {
    this.kpXy = kpXy;
    this.kpHeading = kpHeading;
  }

  /** 调度前设置。过门当拍只提交请求，不能阻塞跟随。 */
  public void onGatePassed(IntConsumer listener) {
    gateListener = listener;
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
    return "PathfindThroughPoses";
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(robot.drive());
  }
}
