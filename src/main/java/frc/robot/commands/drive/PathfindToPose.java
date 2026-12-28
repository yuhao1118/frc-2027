// Auto 和 Back 都从实测起点搜索一次。只有 Back 接受驾驶员在途中接管。
// 交付可用轨迹的当拍开始跟随，等待、取消和定位失效时停车。
package frc.robot.commands.drive;

import static frc.robot.Constants.LOOP_PERIOD_SECONDS;
import static frc.robot.pathplanning.execution.ExecutionLog.recordExit;
import static frc.robot.pathplanning.input.TrajectoryConfig.BUDGET_SECONDS;

import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.follower.PoseController;
import frc.robot.pathplanning.planner.RoutePlanner;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;

public final class PathfindToPose implements Command {
  private final Drive drive;
  private final PoseState state;
  private final DoubleSupplier clock;
  private final RoutePlanner planner;
  private final PoseController controller = new PoseController(LOOP_PERIOD_SECONDS);
  private final Pose2d target;
  private final BooleanSupplier manualOverride;
  private final MotionChecks checks;
  public final ExecutionLog log;
  private final BooleanSupplier permitted;
  // 每次恢复读一次时钟，等路和跟随共用当拍时间。
  private double now;

  public PathfindToPose(
      Drive drive,
      PoseState state,
      DoubleSupplier clock,
      RoutePlanner planner,
      String name,
      String source,
      Pose2d target,
      BooleanSupplier permitted,
      BooleanSupplier manualOverride) {
    this.drive = drive;
    this.state = state;
    this.clock = clock;
    this.planner = planner;
    this.target = target;
    this.manualOverride = manualOverride;
    checks = new MotionChecks(planner.map(), null);
    this.permitted = permitted;
    log = new ExecutionLog(name, source, target, List.of());
  }

  @Override
  public void run(Coroutine cycle) {
    boolean controllerReady = controller.start();
    boolean canDrive =
        controllerReady
            && !manualOverride.getAsBoolean()
            && DriveCommands.canNavigate(state, permitted);
    boolean ready = canDrive && checks.canStart(state.getPose(), state.getVelocity(), target);
    log.recordStart(ready);

    if (!ready) {
      return;
    }

    now = clock.getAsDouble();
    double deadline = now + BUDGET_SECONDS;
    var start = state.getPose();
    planner.startPathSearch(start, target);
    log.recordPlanning(start);
    double waitUntil = checks.beginSegment(start, now, deadline);
    var route =
        DriveCommands.awaitTrajectory(cycle, drive, state, planner, () -> checkMotion(waitUntil));

    if (route == null) {
      return;
    }

    Logger.recordOutput("Pathfinding/Trajectory", route.poses());

    // 单点轨迹交付的当拍就能发速。
    var follower = new GatedTrajectoryFollower(route, controller);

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
      drive.runVelocity(robotVelocity);
      cycle.yield();

      if (!checkMotion(deadline)) {
        return;
      }
    }
  }

  private boolean checkMotion(double deadline) {
    now = clock.getAsDouble();

    if (manualOverride.getAsBoolean()) {
      recordExit("MANUAL_OVERRIDE");
      return false;
    }

    boolean available = DriveCommands.canNavigate(state, permitted);
    return checks.advanceMotion(available, state.getPose(), state.getVelocity(), now, deadline);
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
    return "PathfindToPose";
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }
}
