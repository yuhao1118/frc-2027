// 在已知净空的局部区域内连续通过一串 waypoint。原生 followPath 负责交接和停车。
// 不搜索点间通路。需要重新绕障时由 OpMode 调用 PathfindToPose。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.PathPlannerBridge.FOLLOWER_TOLERANCE;

import com.pathplanner.lib.commandsv3.PathPlannerCommands;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.DistanceTransition;
import com.pathplanner.lib.path.Waypoint;
import frc.robot.pathplanning.PathPlannerBridge;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.wpilib.command3.Coroutine;
import org.wpilib.math.geometry.Pose2d;

public sealed class FollowPath extends NavigationCommand permits PathfindThenFollowPath {
  private DistanceTransition handoff;

  public FollowPath(PathPlannerBridge paths, List<Pose2d> poses, DoubleSupplier clock) {
    super(paths, poses, clock);
  }

  public FollowPath withPathConstraints(PathConstraints requested) {
    checkConfigurable();
    constraints = constraints.min(requested);
    return this;
  }

  public FollowPath withHandoffDistance(double meters) {
    checkConfigurable();
    handoff = new DistanceTransition(meters);
    return this;
  }

  public FollowPath logAs(String taskName) {
    task = taskName;
    return this;
  }

  public FollowPath onlyWhile(BooleanSupplier condition) {
    permitted = condition;
    return this;
  }

  @Override
  final boolean validGoal(Pose2d goal) {
    return super.validGoal(goal) && paths.grid().isCellFree(goal.getTranslation());
  }

  @Override
  void navigate(Coroutine cycle, PathPlannerCommands commands) {
    var run = awaitMotion(cycle, commands.followPath(buildPath()), "Follow waypoints");
    if (stopIfStalled()) {
      return;
    }
    if (!run.successful()) {
      exit("FAULT", "UNSAFE");
      return;
    }
    awaitStop(cycle, poses.getLast());
  }

  final PathPlannerPath buildPath() {
    var points =
        poses.stream()
            .map(p -> Waypoint.pose(p.getTranslation(), p.getRotation(), constraints))
            .toList();
    if (handoff == null) {
      return PathPlannerPath.fromWaypoints(points, FOLLOWER_TOLERANCE);
    }
    return PathPlannerPath.fromWaypoints(points, handoff, FOLLOWER_TOLERANCE);
  }

  @Override
  public String name() {
    return "FollowPath";
  }
}
