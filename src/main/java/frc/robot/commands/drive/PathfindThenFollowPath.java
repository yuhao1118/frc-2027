// 先由库寻路到首个 waypoint，再在同一个原生命令中跟随点列。
// 回调状态覆盖整趟，回调中的位姿属于接近段。停稳仍看点列终点。
package frc.robot.commands.drive;

import static frc.robot.commands.drive.PathfindToPose.exit;

import com.pathplanner.lib.commandsv3.PathPlannerCommands;
import com.pathplanner.lib.controllers.MotionResult;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinding;
import frc.robot.pathplanning.PathPlannerBridge;
import java.util.List;
import java.util.function.DoubleSupplier;
import org.wpilib.command3.Coroutine;
import org.wpilib.math.geometry.Pose2d;

public final class PathfindThenFollowPath extends FollowPath {
  private MotionResult result;

  public PathfindThenFollowPath(PathPlannerBridge paths, List<Pose2d> poses, DoubleSupplier clock) {
    super(paths, poses, clock);
  }

  @Override
  boolean follow(Coroutine cycle, PathPlannerCommands commands, PathPlannerPath path) {
    result = null;
    Pathfinding.setPathfinder(paths.grid().pathfinder());
    var constraints = path.root().waypoint().constraints();
    var motion = commands.pathfindThenFollowPath(path, constraints, outcome -> result = outcome);
    if (!awaitMotion(cycle, motion)) {
      return false;
    }
    if (result == null || result.status() != MotionResult.Status.REACHED) {
      String reason = result == null ? "NOT_STARTED" : result.status().name();
      exit("FAULT", reason);
      return false;
    }
    return true;
  }

  @Override
  public String name() {
    return "PathfindThenFollowPath";
  }
}
