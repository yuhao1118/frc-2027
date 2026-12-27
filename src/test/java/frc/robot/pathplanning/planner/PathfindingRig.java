// 测试只替换官方 Pathfinder 的异步交付时机。地图、车模、候选检查和时间轨迹均用真实实现。
// 所有点与约束按正常接口进入适配层，不依赖背景线程、进程当前地图或日志全局状态。
package frc.robot.pathplanning.planner;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.pathfinding.Pathfinder;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import frc.robot.field.NavigationFixture;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import frc.robot.pathplanning.planner.TrajectorySegment.Gate;
import frc.robot.pathplanning.planner.TrajectorySegment.Sample;
import frc.robot.pathplanning.planner.TrajectorySegment.Timed;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.util.Pair;

public final class PathfindingRig implements Pathfinder {
  public final RoutePlanner planner;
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

  public PathfindingRig(NavigationGrid map) {
    planner = new RoutePlanner(map, model(), this);
  }

  public static TrajectoryConfig model() {
    var chassis = DriveConfig.combatA().drive();
    return TrajectoryConfig.fromDriveLimits(
        Drive.robotConfig(chassis),
        chassis.maxVelocity(),
        chassis.maxOmega(),
        chassis.maxSteerRate(),
        Drive.HEADING_ACCELERATION,
        new Gains(Drive.TRANSLATION_KP, Drive.HEADING_KP),
        14);
  }

  public boolean excludes(Translation2d point, double radius) {
    return guards.stream().anyMatch(cell -> cell.getFirst().getDistance(point) < radius);
  }

  // 跟随测试显式给出门和解析曲线，避免把样本插值精度当成判门行为。
  public static TrajectorySegment segment(List<Gate> gates, DoubleFunction<Sample> curve) {
    var path =
        new PathPlannerTrajectory(List.of()) {
          @Override
          public PathPlannerTrajectoryState sample(double time) {
            var value = curve.apply(time);
            var state = new PathPlannerTrajectoryState();
            state.timeSeconds = time;
            state.pose = value.pose();
            state.fieldSpeeds = new ChassisVelocities(value.vx(), value.vy(), value.omega());

            return state;
          }
        };
    return TrajectorySegment.segmentGoal(
        new Timed(path, Optional.empty()), gates, RouteGoal.through("curve", "test", List.of()));
  }

  public void offer(Translation2d... points) {
    candidate = points;
  }

  @Override
  public boolean isNewPathAvailable() {
    reads++;

    if (fail) {
      throw new IllegalStateException("missing candidate");
    }

    return candidate != null;
  }

  @Override
  public PathPlannerPath getCurrentPath(PathConstraints constraints, GoalEndState end) {
    var points = candidate;
    candidate = null;

    if (points.length == 0) {
      return null;
    }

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
