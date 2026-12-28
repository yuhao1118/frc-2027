// 从当前位姿接入单点或门序。每拍最多接一门，接到停车门就交付本段。
// 主线程按周期记录原始点，校验后重建时间轨迹。回放走相同校验和建轨，不启动搜索。
package frc.robot.pathplanning.planner;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinder;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.RouteGoal;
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

  // 首次出发和停车后的续段共用。只有近点能立刻交付。
  public Poll start(RouteGoal goal, int passed, Pose2d pose) {
    if (goal.requiresWaypoints()) {
      path = new GatePathBuilder(map, limits, goal, passed, pose.getTranslation());
    } else if (goal.nearby(pose)) {
      return new Ready(new TrajectorySegment(pose, goal.target(), limits));
    } else {
      grid.submit(pose.getTranslation(), goal.target(), List.of());
    }

    return Signal.WAITING;
  }

  public void readInputs() {
    grid.readInputs();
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
    var points = grid.takeCandidate(pose.getTranslation());

    if (points == null) {
      return Signal.WAITING;
    }

    var segment = generator.buildLiveGoal(points, pose, velocity, grid.goal());

    if (segment.isEmpty()) {
      return Signal.WAITING;
    }

    grid.finishSearch();
    return new Ready(segment.get());
  }

  // 每拍最多接一门。到达停车门后，下一拍定时并交付。
  private Poll pollSegmentGoal(Pose2d pose, ChassisVelocities velocity) {
    if (!path.startStillValid(pose)) {
      return Signal.FAILED;
    }

    if (path.complete()) {
      var segment = generator.buildSegmentGoal(path, pose, velocity);
      path = null;
      return new Ready(segment);
    }

    if (grid.searching()) {
      var points = grid.takeCandidate(path.end());

      if (points != null && path.tryDetour(points)) {
        grid.finishSearch();
      }
    } else if (!path.tryDirect()) {
      grid.submit(path.end(), path.nextGoal(), path.goal().excludedCells());
    }

    return Signal.WAITING;
  }

  // 首次发车前预热两种路线共用的制动、库定时和跟随。合成直线不提交搜索或运动。
  public TrajectorySegment warmUp() {
    var goal = new Pose2d(24, 0, Rotation2d.ZERO);
    var path =
        new PathPlannerPath(
            PathPlannerPath.waypointsFromPoses(Pose2d.ZERO, goal),
            config.goalTrackingLimits(),
            null,
            new GoalEndState(0, goal.getRotation()));
    var timed =
        generator.timeLiveGoal(path.getAllPathPoints(), Pose2d.ZERO, new ChassisVelocities(), goal);
    return TrajectorySegment.liveGoal(timed, goal, limits);
  }
}
