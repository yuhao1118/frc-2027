// 测试只替换官方 Pathfinder 的异步交付时机。地图、车模、候选检查和时间轨迹均用真实实现。
// 所有点与约束按正常接口进入适配层，不依赖背景线程、进程当前地图或日志全局状态。
package frc.robot.pathplanning;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.pathfinding.Pathfinder;
import frc.robot.field.NavigationFixture;
import frc.robot.field.NavigationMap;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.Arrays;
import java.util.List;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;

public final class PathfindingRig implements Pathfinder {
  public final PathPlannerRoute planner;
  public Translation2d start;
  public Translation2d goal;
  public int submitted;
  public int reads;
  List<Pair<Translation2d, Translation2d>> guards;
  boolean fail;
  private Translation2d[] candidate;

  public PathfindingRig() {
    this(NavigationFixture.practice());
  }

  public PathfindingRig(NavigationMap map) {
    planner = new PathPlannerRoute(map, Drive.robotConfig(DriveConfig.combatA().drive()), this);
  }

  public void offer(Translation2d... points) {
    candidate = points;
  }

  @Override
  public boolean isNewPathAvailable() {
    reads++;
    if (fail) throw new IllegalStateException("missing candidate");
    return candidate != null;
  }

  @Override
  public PathPlannerPath getCurrentPath(PathConstraints constraints, GoalEndState end) {
    var points = candidate;
    candidate = null;
    if (points.length == 0) return null;
    return PathPlannerPath.fromPathPoints(
        Arrays.stream(points).map(PathPoint::new).toList(), constraints, end);
  }

  @Override
  public void setStartPosition(Translation2d position) {
    start = position;
  }

  @Override
  public void setGoalPosition(Translation2d position) {
    goal = position;
    submitted++;
  }

  @Override
  public void setDynamicObstacles(
      List<Pair<Translation2d, Translation2d>> hints, Translation2d position) {
    guards = List.copyOf(hints);
  }
}
