// 将原生搜索结果按必经位姿的顺序接成一张图。
// 每次到访单独注册业务条件，沿途拐点的位置和顺序沿用库的结果。
package frc.robot.pathplanning;

import com.pathplanner.lib.commandsv3.AutoBindings;
import com.pathplanner.lib.path.PathBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.PathNode;
import com.pathplanner.lib.path.Waypoint;
import java.util.List;
import java.util.function.Predicate;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

public final class WaypointPath {
  private final List<Pose2d> goals;
  private final PathPlannerPath[] segments;

  public WaypointPath(List<Pose2d> goals, AutoBindings bindings, Predicate<Pose2d> reached) {
    if (goals.isEmpty()) {
      throw new IllegalArgumentException("At least one waypoint is required");
    }
    this.goals = List.copyOf(goals);
    segments = new PathPlannerPath[goals.size()];
    for (int i = 0; i < goals.size() - 1; i++) {
      var goal = goals.get(i);
      bindings.registerCondition(visitId(i), () -> reached.test(goal));
    }
  }

  /** 必经点不能由附近空格代替。原地转向的原生路径只有一个点。 */
  public boolean setSegment(int index, Translation2d from, PathPlannerPath route) {
    if (route == null) {
      return false;
    }
    var nodes = route.nodes();
    var start = nodes.getFirst().waypoint().position();
    var end = nodes.getLast().waypoint().position();
    if (!from.equals(start) || !goals.get(index).getTranslation().equals(end)) {
      return false;
    }
    segments[index] = route;
    return true;
  }

  public PathPlannerPath build(PathConstraints waypointLimits, double handoffMeters) {
    PathBuilder path = null;
    String condition = null;
    for (int i = 0; i < segments.length; i++) {
      var nodes = segments[i].nodes();
      // 省略搜索起点。若该段没有拐点，上一必经点直接连到下一必经点。
      for (int j = 1; j < nodes.size() - 1; j++) {
        var point = nodes.get(j);
        var corner =
            new PathNode("corner-" + (i + 1) + "-" + j, point.waypoint(), point.endTolerance());
        path = append(path, corner, condition, handoffMeters);
        condition = null;
      }
      var last = nodes.getLast();
      var target = last.waypoint();
      if (!target.constraints().equals(waypointLimits)) {
        target = Waypoint.pose(target.position(), target.rotation(), waypointLimits);
      }
      var required = new PathNode(visitId(i), target, last.endTolerance());
      path = append(path, required, condition, handoffMeters);
      condition = required.id();
    }
    return path.build();
  }

  // PathBuilder 上的条件属于刚刚连接的边，由这条边的起点决定。
  private static PathBuilder append(
      PathBuilder path, PathNode next, String condition, double meters) {
    if (path == null) {
      return PathPlannerPath.startAt(next);
    }
    if (condition != null) {
      return path.withWaypoint(next).withCondition(condition);
    }
    if (meters > 0) {
      return path.withWaypoint(next).withHandoffDistance(meters);
    }
    return path.withWaypoint(next);
  }

  private static String visitId(int index) {
    return "visit-" + (index + 1);
  }
}
