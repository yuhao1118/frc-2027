// 从当前位姿接入单点或门序。每拍最多接一门，预检后只交付第一个停车段。
// 主线程按周期记录原始点，校验后重建时间轨迹。回放走相同校验和建轨，不启动搜索。
package frc.robot.pathplanning.planner;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinder;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.RouteGoal.Point;
import frc.robot.pathplanning.input.TrajectoryConfig;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class RoutePlanner {
  private final NavigationGrid map;
  private final TrajectoryConfig config;
  private final PathConstraints limits;
  private final GridSearch grid;
  private final TrajectoryGenerator generator;
  private int requestId;
  private GatePathBuilder path;

  public RoutePlanner(NavigationGrid map, TrajectoryConfig config, Pathfinder search) {
    this.map = map;
    this.config = config;
    limits = config.limits();
    grid = new GridSearch(map, limits, search);
    generator = new TrajectoryGenerator(map, config);
  }

  public TrajectoryConfig config() {
    return config;
  }

  public NavigationGrid map() {
    return map;
  }

  public int requestId() {
    return requestId;
  }

  // 首次出发和停车后的续段共用。只有近点能立刻交付。
  public Poll start(RouteGoal goal, int passed, Pose2d pose) {
    cancel();

    if (passed == 0) {
      requestId++;
    }

    if (goal.requiresWaypoints()) {
      path = new GatePathBuilder(map, limits, goal, passed, pose.getTranslation());
    } else if (goal.nearby(pose)) {
      return new Ready(TrajectorySegment.nearbyGoal(pose, goal.target(), limits));
    } else {
      grid.submit(pose.getTranslation(), goal.target(), List.of());
    }

    return Signal.WAITING;
  }

  public void readInputs() {
    if (!map.ready()) {
      return;
    }

    int interval = 0;

    if (path != null) {
      interval = path.nextInterval();
    }

    grid.readInputs(requestId, interval);
  }

  public void cancel() {
    path = null;
    grid.finishSearch();
  }

  public sealed interface Poll permits Signal, Ready {}

  public enum Signal implements Poll {
    WAITING,
    FAILED
  }

  public record Ready(TrajectorySegment segment) implements Poll {}

  public Poll poll(Pose2d pose, ChassisVelocities velocity) {
    if (grid.hasInputError()) {
      return Signal.FAILED;
    }

    try {
      if (path != null) {
        return pollSegmentGoal(pose, velocity);
      }

      return pollLiveGoal(pose, velocity);
    } catch (RuntimeException failure) {
      Logger.recordOutput("Pathfinding/GenerationError", failure.toString());

      // 单点搜索可能还有下一条候选。带门路线的建轨失败则不能跳过这道门。
      if (path != null) {
        return Signal.FAILED;
      }

      return Signal.WAITING;
    }
  }

  private Poll pollLiveGoal(Pose2d pose, ChassisVelocities velocity) {
    long before = System.nanoTime();
    var points = grid.takeCandidate(pose.getTranslation(), map::isSegmentFree);

    if (points == null) {
      return Signal.WAITING;
    }

    Logger.recordOutput("Pathfinding/ValidateMs", elapsedMs(before));
    long build = System.nanoTime();
    var segment = generator.buildLiveGoal(points, pose, velocity, grid.goal());
    Logger.recordOutput("Pathfinding/GenerateMs", elapsedMs(build));

    if (segment.isEmpty()) {
      return Signal.WAITING;
    }

    grid.finishSearch();
    return new Ready(segment.get());
  }

  // 每拍最多接一门。所有门都接好，下一拍才做时间参数化。
  private Poll pollSegmentGoal(Pose2d pose, ChassisVelocities velocity) {
    if (!path.startStillValid(pose)) {
      if (grid.searching()) {
        return Signal.WAITING;
      }

      return Signal.FAILED;
    }

    long before = System.nanoTime();

    if (path.complete()) {
      var segment = generator.validateAllAndBuildFirst(path, pose, velocity);
      Logger.recordOutput("Pathfinding/GenerateMs", elapsedMs(before));
      path = null;
      return new Ready(segment);
    }

    if (grid.searching()) {
      var points = grid.takeCandidate(path.end(), path::canTraverse);

      if (points == null || !path.tryDetour(points)) {
        return Signal.WAITING;
      }

      grid.finishSearch();
    } else if (!path.tryDirect()) {
      grid.submit(path.end(), path.nextGoal(), path.goal().excludedCells());
      return Signal.WAITING;
    }

    Logger.recordOutput("Pathfinding/ValidateMs", elapsedMs(before));
    Logger.recordOutput("Pathfinding/Interval", path.nextInterval() - 1);
    return Signal.WAITING;
  }

  // 用同一条合成直线预热单目标和带自转的分段建轨，不提交搜索或运动请求。
  public TrajectorySegment warmUp() {
    // 用接近长段的点数预热库内计算。直线只生成样本，不代表地图上的可通行距离。
    var goal = new Pose2d(24, 0, Rotation2d.ZERO);
    var stop = new Point(goal, true, true, 2, 2, 1);
    var path =
        new PathPlannerPath(
            PathPlannerPath.waypointsFromPoses(Pose2d.ZERO, goal),
            new PathConstraints(
                2,
                2,
                limits.maxAngularVelocityRadPerSec(),
                limits.maxAngularAccelerationRadPerSecSq()),
            null,
            new GoalEndState(0, goal.getRotation()));
    var live =
        generator.timeLiveGoal(
            GridSearch.coordinates(path), Pose2d.ZERO, new ChassisVelocities(), goal);
    var segment = TrajectorySegment.liveGoal(live, goal, limits);

    generator.timeSection(path.getAllPathPoints(), Pose2d.ZERO, new ChassisVelocities(), stop);
    return segment;
  }

  private static double elapsedMs(long start) {
    return (System.nanoTime() - start) / 1e6;
  }
}
