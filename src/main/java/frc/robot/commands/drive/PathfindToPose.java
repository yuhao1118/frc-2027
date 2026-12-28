// 从实测位置规划到下一停车门。停稳后按实测继续，整趟只占用一次 Drive。
// 等路、跟随共用每拍的运动检查。完成、故障和外部取消都经 onExit 停车。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_STABLE_SECONDS;

import frc.robot.PathfindingAssembly;
import frc.robot.controls.DriverControls;
import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.planner.RoutePlanner;
import frc.robot.pathplanning.planner.RoutePlanner.Ready;
import frc.robot.pathplanning.planner.RoutePlanner.Signal;
import frc.robot.pathplanning.planner.TrajectorySegment;
import frc.robot.subsystems.drive.Drive;
import java.util.Set;
import java.util.function.IntConsumer;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class PathfindToPose implements Command {
  private static final double PLAN_WAIT_SECONDS = 1;

  @Override
  public void run(Coroutine cycle) {
    readMotion();
    started = now;

    boolean ready =
        canStart()
            && kpXy > 0
            && kpHeading > 0
            && Double.isFinite(kpXy)
            && Double.isFinite(kpHeading);
    log.recordStart(ready);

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

      // 多圈段已完成轮速预检，下一拍再开始跟随。
      if (route.multiTurn()) {
        cycle.yield();

        if (!readAndCheckMotion()) {
          return;
        }
      }

      if (!follow(cycle, route)) {
        return;
      }

      stoppedAt = route.stopNumber();
    }

    log.recordExit("SUCCESS");
  }

  private TrajectorySegment awaitRoute(Coroutine cycle, int stoppedAt) {
    checks.reset(pose);
    double submitted = now;

    log.recordPlanning(pose);
    var route = planner.start(goal, stoppedAt, pose);

    while (route == Signal.WAITING) {
      drive.stop();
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
    if (goal.requiresWaypoints()
        && now - started + segment.duration() + SETTLE_STABLE_SECONDS
            > planner.config().budgetSeconds()) {
      log.recordExit("TIMEOUT");
      return null;
    }

    Logger.recordOutput("Pathfinding/Trajectory", segment.poses());
    return segment;
  }

  private boolean follow(Coroutine cycle, TrajectorySegment route) {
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

      if (gate != null && goal.requiresWaypoints()) {
        Logger.recordOutput("Pathfinding/Passed", gate.number());
        gateListener.accept(gate.number());
      }

      if (step.status() == Status.SUCCESS) {
        return true;
      }

      drive.runVelocity(step.fieldRelativeVelocity().toRobotRelative(pose.getRotation()));
      cycle.yield();

      if (!readAndCheckMotion()) {
        return false;
      }
    }
  }

  private boolean readAndCheckMotion() {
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
  private final MotionChecks checks;
  private final ExecutionLog log;
  private final boolean validGoal;
  private IntConsumer gateListener = number -> {};
  private boolean practiceOnly;
  private double kpXy;
  private double kpHeading;
  private double started;
  private double now;
  private Pose2d pose;
  private ChassisVelocities measured;

  public PathfindToPose(PathfindingAssembly robot, RouteGoal goal) {
    this(robot, goal, null);
  }

  public PathfindToPose(PathfindingAssembly robot, RouteGoal goal, DriverControls controls) {
    this.robot = robot;
    this.goal = goal;
    this.controls = controls;
    drive = robot.drive();
    planner = robot.planner();
    kpXy = planner.config().kpXy();
    kpHeading = planner.config().kpHeading();
    validGoal = planner.map().ready() && goal.validFor(planner.map());
    checks = new MotionChecks(goal, planner.map());
    String source = "AUTONOMOUS";

    if (controls != null) {
      source = "TELEOP";
    }

    log = new ExecutionLog(goal, source);
  }

  /** 启动前选取本趟反馈，途中停车重建轨迹仍用同一对值。 */
  public void setFeedback(double kpXy, double kpHeading) {
    this.kpXy = kpXy;
    this.kpHeading = kpHeading;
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
    return Set.of(drive);
  }
}
