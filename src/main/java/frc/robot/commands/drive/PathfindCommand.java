// 两种寻路都在一次调度内等路、跟随和停车。子类只决定下一段去哪里。
// 协程每次恢复都先采集实测输入，再查接管、定位、移动净空和时限。
package frc.robot.commands.drive;

import frc.robot.PathfindingAssembly;
import frc.robot.controls.DriverControls;
import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.planner.RoutePlanner;
import frc.robot.pathplanning.planner.RoutePlanner.Poll;
import frc.robot.pathplanning.planner.RoutePlanner.Ready;
import frc.robot.pathplanning.planner.RoutePlanner.Signal;
import frc.robot.pathplanning.planner.TrajectorySegment;
import java.util.Set;
import java.util.function.IntConsumer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

abstract class PathfindCommand implements Command {
  private static final double PLAN_WAIT_SECONDS = 1;

  final RoutePlanner planner;
  final MotionChecks checks;
  final ExecutionLog log;
  Pose2d pose;
  double kpXy;
  double kpHeading;

  private final PathfindingAssembly robot;
  private final DriverControls controls;
  private final boolean validGoal;
  private boolean practiceOnly;
  double deadline;
  double now;
  private ChassisVelocities measured;

  PathfindCommand(
      PathfindingAssembly robot,
      MotionChecks checks,
      ExecutionLog log,
      boolean validGoal,
      DriverControls controls) {
    this.robot = robot;
    this.checks = checks;
    this.log = log;
    this.validGoal = validGoal;
    this.controls = controls;
    planner = robot.planner();
    kpXy = planner.config().kpXy();
    kpHeading = planner.config().kpHeading();
  }

  @Override
  public final void run(Coroutine cycle) {
    boolean ready =
        readStartConditions()
            && kpXy > 0
            && kpHeading > 0
            && Double.isFinite(kpXy)
            && Double.isFinite(kpHeading);
    log.recordStart(ready);

    if (!ready) {
      log.recordExit("FAULT");
      return;
    }

    deadline = now + planner.config().budgetSeconds();

    if (navigate(cycle)) {
      log.recordExit("SUCCESS");
    }
  }

  abstract boolean navigate(Coroutine cycle);

  final TrajectorySegment awaitRoute(Coroutine cycle) {
    checks.reset(pose);
    double submitted = now;
    log.recordPlanning(pose);

    Poll route = Signal.WAITING;

    while (route == Signal.WAITING) {
      robot.drive().stop();
      cycle.yield();

      if (!readAndCheckMotion()) {
        return null;
      }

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

    return segment;
  }

  final boolean follow(Coroutine cycle, TrajectorySegment route, IntConsumer passed) {
    var follower = new GatedTrajectoryFollower(route, planner.config(), kpXy, kpHeading);

    log.recordFeedback(kpXy, kpHeading);

    while (true) {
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

      if (gate != null && passed != null) {
        passed.accept(gate.number());
      }

      if (step.status() == Status.SUCCESS) {
        return true;
      }

      robot.drive().runVelocity(step.fieldRelativeVelocity().toRobotRelative(pose.getRotation()));
      cycle.yield();

      if (!readAndCheckMotion()) {
        return false;
      }
    }
  }

  final boolean readAndCheckMotion() {
    boolean available = readMotionState();

    if (controls != null && controls.manualOverride()) {
      log.recordExit("MANUAL_OVERRIDE");
      return false;
    }
    if (!available || !checks.advanceMotion(pose)) {
      log.recordExit("FAULT");
      return false;
    }
    if (now >= deadline) {
      log.recordExit("TIMEOUT");
      return false;
    }

    return true;
  }

  private boolean readMotionState() {
    now = robot.clock().getAsDouble();
    pose = robot.poseState().getPose();
    measured = robot.poseState().getVelocity();

    return robot.poseState().precise()
        && robot.alliance().get().orElse(null) == Alliance.BLUE
        && (!practiceOnly || (!RobotState.isFMSAttached() && !RobotState.isEStopped()))
        && checks.isFinite(pose, measured);
  }

  private boolean readStartConditions() {
    boolean available = readMotionState();

    return available
        && validGoal
        && (controls == null || !controls.manualOverride())
        && checks.startClear(pose, measured);
  }

  @Override
  public final void onExit() {
    robot.drive().stop();
    planner.cancel();
  }

  @Override
  public final void onCancel() {
    log.recordExit("CANCELLED");
  }

  public void requirePracticeStation() {
    practiceOnly = true;
  }

  public boolean preview() {
    boolean ready = readStartConditions();
    log.recordPreview(ready);
    return ready;
  }

  public void clearPreview() {
    log.clearPreview();
  }

  @Override
  public final String name() {
    return getClass().getSimpleName();
  }

  @Override
  public final Set<Mechanism> requirements() {
    return Set.of(robot.drive());
  }
}
