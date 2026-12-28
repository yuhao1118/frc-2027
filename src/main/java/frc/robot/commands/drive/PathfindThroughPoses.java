// 从实测起点逐段行驶。停车门通过后从当前车位继续，全程只用一份时间预算。
// 实际通过且方向、净空都合格后，才向 OpMode 交付一次全程门号。
package frc.robot.commands.drive;

import static frc.robot.Constants.LOOP_PERIOD_SECONDS;
import static frc.robot.pathplanning.execution.ExecutionLog.recordExit;
import static frc.robot.pathplanning.input.TrajectoryConfig.BUDGET_SECONDS;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_STABLE_SECONDS;

import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.follower.PoseController;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.planner.RoutePlanner;
import frc.robot.pathplanning.planner.TrajectorySegment;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.List;
import java.util.Set;
import java.util.function.BiPredicate;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.IntConsumer;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

public final class PathfindThroughPoses implements Command {
  private final Drive drive;
  private final PoseState state;
  private final DoubleSupplier clock;
  private final RoutePlanner planner;
  private final PoseController controller = new PoseController(LOOP_PERIOD_SECONDS);
  private final List<Point> waypoints;
  private final MotionChecks checks;
  public final ExecutionLog log;
  private final BooleanSupplier permitted;
  // 每次恢复读一次时钟，等路和跟随共用当拍时间。
  private double now;
  private IntConsumer gateListener = number -> {};

  public PathfindThroughPoses(
      Drive drive,
      PoseState state,
      DoubleSupplier clock,
      RoutePlanner planner,
      String name,
      String source,
      List<Point> waypoints,
      BiPredicate<Translation2d, Translation2d> extraClearance,
      BooleanSupplier permitted) {
    this.drive = drive;
    this.state = state;
    this.clock = clock;
    this.planner = planner;
    this.waypoints = waypoints;
    checks = new MotionChecks(planner.map(), extraClearance);
    this.permitted = permitted;

    var target = waypoints.isEmpty() ? Pose2d.ZERO : waypoints.getLast().pose();
    log = new ExecutionLog(name, source, target, waypoints);
  }

  @Override
  public void run(Coroutine cycle) {
    boolean controllerReady = controller.start();
    boolean canDrive = controllerReady && DriveCommands.canNavigate(state, permitted);
    boolean ready = canDrive && checks.canStart(state.getPose(), state.getVelocity(), waypoints);
    log.recordStart(ready);

    if (!ready) {
      return;
    }

    now = clock.getAsDouble();
    double deadline = now + BUDGET_SECONDS;
    int stoppedAt = 0;

    while (stoppedAt < waypoints.size()) {
      var start = state.getPose();
      planner.startPathSearch(start, waypoints, stoppedAt, checks::canTraverse);
      log.recordPlanning(start);
      double waitUntil = checks.beginSegment(start, now, deadline);
      var route =
          DriveCommands.awaitTrajectory(cycle, drive, state, planner, () -> checkMotion(waitUntil));

      if (route == null) {
        return;
      }
      if (now + route.duration() + SETTLE_STABLE_SECONDS > deadline) {
        recordExit("TIMEOUT");
        return;
      }

      Logger.recordOutput("Pathfinding/Trajectory", route.poses());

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

  private boolean follow(Coroutine cycle, TrajectorySegment route, double deadline) {
    var follower = new GatedTrajectoryFollower(route, controller);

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

      var robotVelocity = step.fieldRelativeVelocity().toRobotRelative(pose.getRotation());
      drive.runVelocity(robotVelocity);
      cycle.yield();

      if (!checkMotion(deadline)) {
        return false;
      }
    }
  }

  private boolean checkMotion(double deadline) {
    now = clock.getAsDouble();

    boolean available = DriveCommands.canNavigate(state, permitted);
    return checks.advanceMotion(available, state.getPose(), state.getVelocity(), now, deadline);
  }

  /** 调度前设置。过门当拍只提交请求，不能阻塞跟随。 */
  public void onGatePassed(IntConsumer listener) {
    gateListener = listener;
  }

  @Override
  public void onExit() {
    drive.stop();
    planner.cancel();
  }

  @Override
  public void onCancel() {
    recordExit("CANCELLED");
  }

  @Override
  public String name() {
    return "PathfindThroughPoses";
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }
}
