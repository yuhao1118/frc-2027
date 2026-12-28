// 从当前位姿接入单点或门序。每拍最多接一门，接到停车门就交付本段。
// 主线程按周期记录原始点，校验后重建时间轨迹。回放走相同校验和建轨，不启动搜索。
package frc.robot.pathplanning.planner;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.pathfinding.LocalADStar;
import com.pathplanner.lib.pathfinding.Pathfinder;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.TrajectoryConfig;
import java.util.Arrays;
import java.util.List;
import java.util.function.BiPredicate;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.InterpolatingTreeMap;
import org.wpilib.math.interpolation.InverseInterpolator;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class RoutePlanner {
  private final NavigationGrid map;
  private final TrajectoryConfig model;
  private final PathConstraints goalLimits;
  private final GridSearch grid;
  private final TrajectoryGenerator generator;
  private GatePathBuilder path;

  // 原生线程没有关闭入口，在线启动时才创建，同一进程重启仍复用它。
  private static final class Search {
    static final Pathfinder INSTANCE = new LocalADStar();
  }

  public static RoutePlanner create(NavigationGrid map, TrajectoryConfig model, boolean replay) {
    if (replay || !map.ready()) {
      return new RoutePlanner(map, model, null);
    }

    return new RoutePlanner(map, model, Search.INSTANCE);
  }

  RoutePlanner(NavigationGrid map, TrajectoryConfig model, Pathfinder search) {
    this.map = map;
    this.model = model;
    goalLimits = model.goalTrackingLimits();
    grid = new GridSearch(map, model.limits(), search);
    generator = new TrajectoryGenerator(model);
  }

  public NavigationGrid map() {
    return map;
  }

  public void start(Pose2d start, Pose2d target) {
    grid.prepare(null);
    grid.submit(start.getTranslation(), target);
  }

  // 只连接到下一个停车门。续段从实测位置开始，全程门号保持不变。
  public void start(
      Pose2d start,
      List<Point> waypoints,
      int passed,
      BiPredicate<Translation2d, Translation2d> canTraverse) {
    path = new GatePathBuilder(waypoints, passed, start.getTranslation(), model, canTraverse);
    grid.prepare(canTraverse);
    grid.submit(path.end(), path.nextGoal());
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
    var positions = grid.takeCandidate(pose.getTranslation());

    if (positions == null) {
      return Signal.WAITING;
    }

    var rounded = smooth(positions);

    // 圆角可能切进障碍，整条退回原始折线。两者都不通就等下一个候选。
    if (isClear(rounded)) {
      positions = rounded;
    } else if (!isClear(positions)) {
      return Signal.WAITING;
    }

    var points = Arrays.stream(positions).map(p -> new PathPoint(p, null, goalLimits)).toList();
    var segment = generator.buildLiveGoal(points, pose, velocity, grid.goal());

    grid.finishSearch();
    return new Ready(segment);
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

    var points = grid.takeCandidate(path.end());

    if (points == null || !path.append(points)) {
      return Signal.WAITING;
    }

    if (path.complete()) {
      grid.finishSearch();
    } else {
      grid.submit(path.end(), path.nextGoal());
    }

    return Signal.WAITING;
  }

  // 单点只验最终采用的折线。带门路线由 GatePathBuilder 逐门确认通行与方向。
  private boolean isClear(Translation2d[] points) {
    for (int i = 1; i < points.length; i++) {
      var a = points[i - 1];
      var b = points[i];

      if (a.getDistance(b) < 1e-6 || !map.isSegmentFree(a, b)) {
        return false;
      }
    }

    return true;
  }

  private Translation2d[] smooth(Translation2d[] positions) {
    var alongPath =
        new InterpolatingTreeMap<Double, Translation2d>(
            InverseInterpolator.forDouble(), Translation2d::interpolate);
    double length = 0;
    alongPath.put(0., positions[0]);

    for (int i = 1; i < positions.length; i++) {
      length += positions[i].getDistance(positions[i - 1]);
      alongPath.put(length, positions[i]);
    }

    // 先按弧长等距取样，再用车身尺度的窗口平滑，首尾锚点不动。
    int last = positions.length - 1;
    double step = length / last;
    int radius = (int) Math.round(model.smoothingDistance() / step);
    var uniform = positions.clone();

    for (int i = 1; i < last; i++) {
      uniform[i] = alongPath.get(i * step);
    }

    var rounded = positions.clone();

    for (int i = 1; i < last; i++) {
      int span = Math.min(radius, Math.min(i, last - i));
      var sum = uniform[i];

      for (int j = 1; j <= span; j++) {
        sum = sum.plus(uniform[i - j]).plus(uniform[i + j]);
      }

      rounded[i] = sum.div(2 * span + 1);
    }

    return rounded;
  }

  // 首次发车前预热两种路线共用的制动、库定时和跟随。合成直线不提交搜索或运动。
  public TrajectorySegment warmUp() {
    var goal = new Pose2d(24, 0, Rotation2d.ZERO);
    var path =
        new PathPlannerPath(
            PathPlannerPath.waypointsFromPoses(Pose2d.ZERO, goal),
            goalLimits,
            null,
            new GoalEndState(0, goal.getRotation()));
    return generator.buildLiveGoal(
        path.getAllPathPoints(), Pose2d.ZERO, new ChassisVelocities(), goal);
  }
}
