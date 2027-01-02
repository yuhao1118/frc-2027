// 先由库寻路到首个 waypoint，再在同一个原生命令中跟随点列。
// 回调状态覆盖整趟，回调中的位姿属于接近段。停稳仍看点列终点。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.PathPlannerBridge.DEFAULT_STOP_TIMEOUT_SECONDS;
import static frc.robot.pathplanning.PathPlannerBridge.STALL_TIMEOUT_SECONDS;
import static frc.robot.pathplanning.PathPlannerBridge.buildPath;
import static frc.robot.pathplanning.PathPlannerBridge.recordExit;
import static frc.robot.pathplanning.PathPlannerBridge.recordGoals;

import com.pathplanner.lib.commandsv3.PathPlannerCommands;
import com.pathplanner.lib.controllers.MotionResult;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.DistanceTransition;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.pathfinding.Pathfinding;
import frc.robot.pathplanning.PathPlannerBridge;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

public final class PathfindThenFollowPath implements Command {
  private final PathPlannerBridge bridge;
  private List<Pose2d> poses = List.of();
  private PathConstraints constraints;
  private EndTolerance stopTolerance = PathPlannerBridge.DEFAULT_STOP_TOLERANCE;
  private double stopTimeoutSeconds = DEFAULT_STOP_TIMEOUT_SECONDS;
  private BooleanSupplier permitted = () -> true;
  private String task = name();
  private boolean configurationLocked;
  private boolean previewing;
  private boolean stalled;
  private boolean succeeded;
  private DistanceTransition handoff;
  private MotionResult motionResult;

  public PathfindThenFollowPath(PathPlannerBridge bridge) {
    this.bridge = bridge;
    constraints = bridge.pathConstraints();
  }

  public PathfindThenFollowPath withWaypoints(List<Pose2d> poses) {
    checkConfigurable();
    if (poses.isEmpty()) {
      throw new IllegalArgumentException("At least one waypoint is required");
    }
    this.poses = List.copyOf(poses);
    return this;
  }

  public PathfindThenFollowPath withPathConstraints(PathConstraints requested) {
    checkConfigurable();
    constraints = constraints.min(requested);
    return this;
  }

  public PathfindThenFollowPath withHandoffDistance(double meters) {
    checkConfigurable();
    handoff = new DistanceTransition(meters);
    return this;
  }

  /** 只约束路径末点的停稳，不改变中间点的交接距离。 */
  public PathfindThenFollowPath withStopTolerance(Distance distance, Angle angle) {
    checkConfigurable();
    stopTolerance = new EndTolerance(distance, angle);
    return this;
  }

  /** 原生运动结束后等待实测停稳的上限，默认 2 秒。 */
  public PathfindThenFollowPath withStopTimeout(double seconds) {
    checkConfigurable();
    if (!Double.isFinite(seconds) || seconds <= 0) {
      throw new IllegalArgumentException("Stop timeout must be finite and positive");
    }
    stopTimeoutSeconds = seconds;
    return this;
  }

  public PathfindThenFollowPath logAs(String taskName) {
    checkConfigurable();
    task = taskName;
    return this;
  }

  public PathfindThenFollowPath onlyWhile(BooleanSupplier condition) {
    checkConfigurable();
    permitted = condition;
    return this;
  }

  private void checkConfigurable() {
    if (configurationLocked) {
      throw new IllegalStateException(name() + " already in use");
    }
  }

  @Override
  public void run(Coroutine cycle) {
    motionResult = null;
    stalled = false;
    succeeded = false;
    previewing = false;
    configurationLocked = true;
    recordGoals(task, poses, "FOLLOWING");

    var gains = bridge.readFollowerGains();
    if (!bridge.checkStart(poses, gains, this::mayDrive)) {
      return;
    }

    Pathfinding.setPathfinder(bridge.grid().pathfinder());
    PathPlannerCommands nativeCommands = bridge.createCommands(cycle, gains.get(), this::mayDrive);
    PathPlannerPath path = buildPath(poses, constraints, handoff, stopTolerance);
    Command pathfindThenFollowCommand =
        nativeCommands.pathfindThenFollowPath(path, constraints, outcome -> motionResult = outcome);

    var stallTimer = new Debouncer(STALL_TIMEOUT_SECONDS);
    BooleanSupplier shouldInterrupt =
        () -> {
          stalled = stallTimer.calculate(bridge.isStationary());
          return stalled || !mayDrive();
        };
    cycle.await(pathfindThenFollowCommand.until(shouldInterrupt).named("Follow waypoints"));

    if (stalled) {
      recordExit("TIMEOUT", "STALLED");
      return;
    }
    if (motionResult == null || motionResult.status() != MotionResult.Status.REACHED) {
      String reason = motionResult == null ? "NOT_STARTED" : motionResult.status().name();
      recordExit("FAULT", reason);
      return;
    }

    succeeded =
        bridge.awaitStop(cycle, poses.getLast(), stopTimeoutSeconds, this::mayDrive, stopTolerance);
  }

  private boolean mayDrive() {
    return permitted.getAsBoolean() && !RobotState.isEStopped() && bridge.hasValidPoseAndVelocity();
  }

  public boolean succeeded() {
    return succeeded;
  }

  public void recordPreview() {
    if (!previewing) {
      configurationLocked = true;
      previewing = true;
      recordGoals(task, poses, "PREVIEW");
    }
  }

  public void clearPreview() {
    if (previewing) {
      previewing = false;
      recordGoals("", List.of(), "INACTIVE");
    }
  }

  @Override
  public void onCancel() {
    succeeded = false;
    recordExit("CANCELLED", "CANCELLED");
  }

  @Override
  public void onExit() {
    bridge.drive().stop();
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(bridge.drive());
  }

  @Override
  public String name() {
    return "PathfindThenFollowPath";
  }
}
