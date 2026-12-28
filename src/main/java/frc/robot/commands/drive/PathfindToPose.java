// 从实测位置规划到下一停车门。停稳后按实测继续，整趟只占用一次 Drive。
// 等路、跟随共用每拍的运动检查。完成、故障和外部取消都经 onExit 停车。
package frc.robot.commands.drive;

import frc.robot.PathfindingAssembly;
import frc.robot.controls.DriverControls;
import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import frc.robot.pathplanning.planner.RoutePlanner;
import frc.robot.pathplanning.planner.RoutePlanner.Ready;
import frc.robot.pathplanning.planner.RoutePlanner.Signal;
import frc.robot.pathplanning.planner.TrajectorySegment;
import frc.robot.subsystems.drive.Drive;
import java.util.Optional;
import java.util.Set;
import java.util.function.IntConsumer;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class PathfindToPose implements Command {
  private static final double PLAN_WAIT_SECONDS = 1;

  // 每次循环至少通过一次 awaitNextCycle 让出，WPILib 的检查只识别直接写的 yield。
  @Override
  @SuppressWarnings("WPILib.CoroutineYieldInLoop")
  public void run(Coroutine cycle) {
    readMotion();
    started = now;

    // 三桩启动时只读一次。停车后重建的是下一段轨迹，增益和总时限不变。
    var feedback = readFeedback.get();
    boolean ready = canStart() && feedback.isPresent();
    log.recordStart(pose, planner.requestId(), ready);

    if (!ready) {
      log.recordExit("FAULT");
      return;
    }

    int stoppedAt = 0;

    while (stoppedAt < goal.lastGateNumber()) {
      var route = awaitRoute(cycle, stoppedAt);

      if (route == null) {
        return;
      }
      if (!follow(cycle, route, feedback.get())) {
        return;
      }

      stoppedAt = route.stopNumber();
    }

    log.recordExit("SUCCESS");
  }

  @SuppressWarnings("WPILib.CoroutineYieldInLoop")
  private boolean follow(Coroutine cycle, TrajectorySegment route, Gains feedback) {
    var follower = new GatedTrajectoryFollower(route, planner.config(), feedback);

    log.recordFeedback(follower.feedback());

    do {
      var step = follower.step(now, pose, measured);
      log.recordReference(step);

      if (step.status() == Status.TIMEOUT) {
        log.recordExit("TIMEOUT");
        return false;
      }
      if (!checks.advanceReference(pose, measured, step)) {
        log.recordExit("FAULT");
        return false;
      }

      var gate = step.passedGate();

      if (gate != null) {
        log.recordGate(gate.number());

        if (goal.requiresWaypoints()) {
          gateListener.accept(gate.number());
        }
      }

      if (step.status() == Status.SUCCESS) {
        drive.stop();
        return true;
      }

      drive.runVelocity(step.fieldRelativeVelocity().toRobotRelative(pose.getRotation()));
    } while (awaitNextCycle(cycle));

    return false;
  }

  // 近点当拍就绪。异步搜索和逐门建轨都在停车时等待，拒收候选不会重置时限。
  @SuppressWarnings("WPILib.CoroutineYieldInLoop")
  private TrajectorySegment awaitRoute(Coroutine cycle, int stoppedAt) {
    checks.reset(pose);
    double submitted = now;
    var route = planner.start(goal, stoppedAt, pose);

    if (stoppedAt == 0) {
      log.recordSubmission(planner.requestId());
    }

    while (route == Signal.WAITING) {
      drive.stop();
      log.recordWaitingForRoute();

      if (!awaitNextCycle(cycle)) {
        return null;
      }

      log.recordWaitSeconds(now - submitted);

      if (now - submitted >= PLAN_WAIT_SECONDS) {
        log.recordExit("TIMEOUT");
        return null;
      }

      route = planner.poll(pose, measured);
    }

    if (!(route instanceof Ready(var segment))) {
      log.recordExit("FAULT");
      return null;
    }
    if (goal.requiresWaypoints()
        && now - started + segment.duration() > planner.config().budgetSeconds()) {
      log.recordExit("TIMEOUT");
      return null;
    }

    log.recordSegment(segment);

    // 多圈的组合轮速预检和第一拍跟随分开，避免挤在同一个 10 ms 周期。
    if (segment.multiTurn() && !awaitNextCycle(cycle)) {
      return null;
    }

    return segment;
  }

  private boolean awaitNextCycle(Coroutine cycle) {
    log.endStep();
    cycle.yield();
    log.beginStep();
    readMotion();

    if (controls != null && controls.manualOverride()) {
      log.recordExit("MANUAL_OVERRIDE");
      return false;
    }
    if (!canDrive() || !checks.advanceMotion(pose)) {
      log.recordExit("FAULT");
      return false;
    }
    if (now - started >= planner.config().budgetSeconds()) {
      log.recordExit("TIMEOUT");
      return false;
    }

    return true;
  }

  private void readMotion() {
    now = robot.clock().getAsDouble();
    pose = robot.poseState().getPose();
    measured = robot.poseState().getVelocity();
  }

  private boolean canDrive() {
    return robot.poseState().precise()
        && robot.alliance().get().orElse(null) == Alliance.BLUE
        && (!practiceOnly || (!RobotState.isFMSAttached() && !RobotState.isEStopped()))
        && checks.isFinite(pose, measured);
  }

  private boolean canStart() {
    return validGoal
        && canDrive()
        && (controls == null || !controls.manualOverride())
        && checks.startClear(pose, measured);
  }

  @Override
  public void onExit() {
    drive.stop();
    planner.cancel();
    log.clearReferenceSpeed();
  }

  @Override
  public void onCancel() {
    log.recordExit("CANCELLED");
  }

  private final PathfindingAssembly robot;
  private final Drive drive;
  private final RoutePlanner planner;
  private final RouteGoal goal;
  private final DriverControls controls;
  private final Supplier<Optional<Gains>> readFeedback;
  private final MotionChecks checks;
  private final ExecutionLog log;
  private final boolean validGoal;
  private IntConsumer gateListener = number -> {};
  private boolean practiceOnly;
  private double started;
  private double now;
  private Pose2d pose;
  private ChassisVelocities measured;

  public PathfindToPose(PathfindingAssembly robot, RouteGoal goal) {
    this(robot, goal, (DriverControls) null);
  }

  public PathfindToPose(PathfindingAssembly robot, RouteGoal goal, DriverControls controls) {
    this(robot, goal, controls, () -> Optional.of(robot.planner().config().gains()));
  }

  public PathfindToPose(
      PathfindingAssembly robot, RouteGoal goal, Supplier<Optional<Gains>> feedback) {
    this(robot, goal, null, feedback);
  }

  private PathfindToPose(
      PathfindingAssembly robot,
      RouteGoal goal,
      DriverControls controls,
      Supplier<Optional<Gains>> feedback) {
    this.robot = robot;
    this.goal = goal;
    this.controls = controls;
    readFeedback = feedback;
    drive = robot.drive();
    planner = robot.planner();
    validGoal = planner.map().ready() && goal.validFor(planner.map());
    checks = new MotionChecks(goal, planner.map());
    log = new ExecutionLog(goal, planner.config(), planner.map(), controls == null);
  }

  /** 由 OpMode 在调度前设置。过门当拍只提交请求，不能阻塞跟随。 */
  public void onGatePassed(IntConsumer listener) {
    gateListener = listener;
  }

  public void requirePracticeStation() {
    practiceOnly = true;
  }

  public boolean preview() {
    readMotion();
    boolean ready = canStart();
    log.recordPreview(pose, planner.requestId(), ready);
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
    return Set.of(drive);
  }
}
