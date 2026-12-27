// 从当前位姿接入单点或门序。每拍最多接一门，预检后只交付第一个停车段。
// 主线程按周期记录原始点，校验后重建时间轨迹。回放走相同校验和建轨，不启动搜索。
package frc.robot.pathplanning.planner;

import com.pathplanner.lib.path.PathConstraints;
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
  private String lastRejection = "";
  private GatePathBuilder path;

  // 建轨后会清空 path。保留区间号，回放时仍能核对候选所属的区间。
  private int retainedInterval;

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

  String rejectionReason() {
    return lastRejection;
  }

  // 首次出发和停车后的续段共用。只有近点能立刻交付。
  public Poll start(RouteGoal goal, int passed, Pose2d pose) {
    cancel();

    if (passed == 0) {
      requestId++;
    }

    lastRejection = "";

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

    int interval = retainedInterval;

    if (path != null) {
      interval = path.nextInterval();
    }

    int request = 0;

    if (interval != 0) {
      request = requestId;
    }

    grid.readInputs(request, interval);
  }

  public void cancel() {
    path = null;
    retainedInterval = 0;
    grid.finishSearch();
  }

  public sealed interface Poll permits Signal, Ready {}

  public enum Signal implements Poll {
    WAITING,
    SEARCH_ERROR,
    INVALID_TASK
  }

  public record Ready(TrajectorySegment segment) implements Poll {}

  public Poll poll(Pose2d pose, ChassisVelocities velocity) {
    if (grid.hasInputError()) {
      return Signal.SEARCH_ERROR;
    }

    Poll answer = Signal.WAITING;

    if (path != null) {
      answer = pollSegmentGoal(pose, velocity);
    } else if (grid.searching()) {
      answer = pollLiveGoal(pose, velocity);
    }

    Logger.recordOutput("Pathfinding/RejectReason", lastRejection);
    return answer;
  }

  private Poll pollSegmentGoal(Pose2d pose, ChassisVelocities velocity) {
    if (!path.startStillValid(pose)) {
      if (grid.searching()) {
        return waitAfterRejection("START_DRIFT");
      }

      return invalidTask("START_DRIFT");
    }

    long before = System.nanoTime();

    try {
      if (grid.searching()) {
        return pollDetour(before);
      }

      if (path.complete()) {
        var segment = generator.validateAllAndBuildFirst(path, pose, velocity);
        retainedInterval = path.nextInterval();
        path = null;
        Logger.recordOutput("Pathfinding/GenerateMs", elapsedMs(before));

        return new Ready(segment);
      }

      if (path.tryDirect()) {
        return connected(before);
      }

      grid.submit(path.end(), path.nextGoal(), path.goal().excludedCells());
      return Signal.WAITING;
    } catch (RuntimeException failure) {
      return sectionFailed(failure);
    }
  }

  private Poll pollDetour(long before) {
    if (!grid.hasCandidate()) {
      return Signal.WAITING;
    }

    var points = grid.takeCandidate();
    var issue = grid.checkCandidate(points, path.end(), path::canTraverse);

    if (issue.isPresent()) {
      return waitAfterRejection(issue.get().name());
    }
    if (!path.tryDetour(points)) {
      return waitAfterRejection("BLOCKED_JOIN_" + path.nextInterval());
    }

    return connected(before);
  }

  private Poll pollLiveGoal(Pose2d pose, ChassisVelocities velocity) {
    if (!grid.hasCandidate()) {
      return Signal.WAITING;
    }

    long before = System.nanoTime();
    var points = grid.takeCandidate();
    var issue = grid.checkCandidate(points, pose.getTranslation(), map::isSegmentFree);

    Logger.recordOutput("Pathfinding/ValidateMs", elapsedMs(before));

    if (issue.isPresent()) {
      return waitAfterRejection(issue.get().name());
    }

    long build = System.nanoTime();

    try {
      var segment = generator.buildLiveGoal(points, pose, velocity, grid.goal());

      if (segment.isEmpty()) {
        return waitAfterRejection("INVALID_TRAJECTORY");
      }

      grid.finishSearch();
      return new Ready(segment.get());
    } catch (RuntimeException failure) {
      Logger.recordOutput("Pathfinding/GenerationError", failure.toString());
      return waitAfterRejection("GENERATION_FAILED");
    } finally {
      Logger.recordOutput("Pathfinding/GenerateMs", elapsedMs(build));
    }
  }

  private Poll connected(long before) {
    lastRejection = "";
    grid.finishSearch();
    Logger.recordOutput("Pathfinding/ValidateMs", elapsedMs(before));
    Logger.recordOutput("Pathfinding/Interval", path.nextInterval() - 1);

    // 接好当前门还不能发车。每拍最多接一道门，全部接好后再建轨。
    return Signal.WAITING;
  }

  private Poll sectionFailed(RuntimeException error) {
    Logger.recordOutput("Pathfinding/GenerationError", error.toString());
    return invalidTask(
        "INVALID_SECTION_" + Math.min(path.nextInterval(), path.goal().points().size()));
  }

  // 搜索还可能交付新候选。拒收这一条时沿用原来的等待截止时间。
  private Poll waitAfterRejection(String reason) {
    lastRejection = reason;
    return Signal.WAITING;
  }

  private Poll invalidTask(String reason) {
    lastRejection = reason;
    retainedInterval = path.nextInterval();
    path = null;
    grid.finishSearch();

    return Signal.INVALID_TASK;
  }

  // 用同一条合成直线预热单目标和带自转的分段建轨，不提交搜索或运动请求。
  public TrajectorySegment warmUp() {
    // 用接近长段的点数预热库内计算。直线只生成样本，不代表地图上的可通行距离。
    var goal = new Pose2d(24, 0, Rotation2d.ZERO);
    var stop = new Point(goal, true, true, 2, 2, 1);
    var path = GatePathBuilder.straightForWarmUp(stop, limits);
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
