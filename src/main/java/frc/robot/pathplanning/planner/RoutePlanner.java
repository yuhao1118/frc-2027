// 从当前位姿接入单点或门序。每拍最多接一门，所有门接好后一次建轨。
// 主线程按周期取原始点，校验后重建时间轨迹。回放走相同校验和建轨，不启动搜索。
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
import org.littletonrobotics.junction.inputs.LoggableInputs;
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
  private GatePathBuilder gatePath;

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

  public void startPathSearch(Pose2d start, Pose2d target) {
    grid.prepare(null);
    grid.submit(start.getTranslation(), target);
  }

  public void startPathSearch(
      Pose2d start, List<Point> waypoints, BiPredicate<Translation2d, Translation2d> canTraverse) {
    gatePath = new GatePathBuilder(waypoints, start.getTranslation(), model, canTraverse);
    grid.prepare(canTraverse);
    grid.submit(gatePath.end(), gatePath.nextGoal());
  }

  public LoggableInputs pollInputs() {
    return grid.pollInputs();
  }

  public void cancel() {
    gatePath = null;
    grid.finishSearch();
  }

  public sealed interface PlanningResult permits PlanningStatus, TrajectorySegment {}

  public enum PlanningStatus implements PlanningResult {
    IN_PROGRESS,
    FAILED
  }

  // 每拍推进一次。单点拿到可用路径就建轨，多点接到终点的下一拍才建轨。
  public PlanningResult advancePlanning(Pose2d pose, ChassisVelocities velocity) {
    if (grid.hasInputError()) {
      return PlanningStatus.FAILED;
    }

    try {
      if (gatePath == null) {
        return buildSingleGoalTrajectory(pose, velocity);
      }
      if (!gatePath.startStillValid(pose)) {
        return PlanningStatus.FAILED;
      }
      if (gatePath.allGatesConnected()) {
        var trajectory = generator.buildGatedTrajectory(gatePath, pose, velocity);
        gatePath = null;
        return trajectory;
      }

      connectNextGate();
      return PlanningStatus.IN_PROGRESS;
    } catch (RuntimeException failure) {
      Logger.recordOutput("Pathfinding/GenerationError", failure.toString());

      // 单点搜索可能还有下一条候选。带门路线的建轨失败则不能跳过这道门。
      if (gatePath != null) {
        return PlanningStatus.FAILED;
      }

      return PlanningStatus.IN_PROGRESS;
    }
  }

  private PlanningResult buildSingleGoalTrajectory(Pose2d pose, ChassisVelocities velocity) {
    var positions = grid.candidateFrom(pose.getTranslation());

    if (positions == null) {
      return PlanningStatus.IN_PROGRESS;
    }

    var rounded = smooth(positions);

    // 圆角可能切进障碍，整条退回原始折线。两者都不通就等下一个候选。
    if (isClear(rounded)) {
      positions = rounded;
    } else if (!isClear(positions)) {
      return PlanningStatus.IN_PROGRESS;
    }

    var points = Arrays.stream(positions).map(p -> new PathPoint(p, null, goalLimits)).toList();
    var segment = generator.buildLiveGoal(points, pose, velocity, grid.goal());

    grid.finishSearch();
    return segment;
  }

  private void connectNextGate() {
    var points = grid.candidateFrom(gatePath.end());

    if (points == null || !gatePath.append(points)) {
      return;
    }
    if (gatePath.allGatesConnected()) {
      grid.finishSearch();
      return;
    }

    grid.submit(gatePath.end(), gatePath.nextGoal());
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
