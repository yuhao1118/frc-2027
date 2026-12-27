// 把已核准的单目标折线或带门区间变成 PathPlanner 时间轨迹。
// 单目标可以修圆，带门区间保留切向、朝向与逐点约束。这里不持有搜索或跟随进度。
package frc.robot.pathplanning.planner;

import static frc.robot.pathplanning.input.TrajectoryConfig.GOAL_TOLERANCE_METERS;
import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_STABLE_SECONDS;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.RouteGoal.Point;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.planner.TrajectorySegment.Timed;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.BiPredicate;
import java.util.function.DoubleFunction;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.trajectory.TrapezoidProfile.Constraints;
import org.wpilib.math.trajectory.TrapezoidProfile.State;

final class TrajectoryGenerator {
  private final NavigationGrid map;
  private final TrajectoryConfig model;
  private final PathConstraints goalLimits;

  TrajectoryGenerator(NavigationGrid map, TrajectoryConfig model) {
    this.map = map;
    this.model = model;
    goalLimits = model.goalTrackingLimits();
  }

  Optional<TrajectorySegment> buildLiveGoal(
      Translation2d[] raw, Pose2d start, ChassisVelocities velocity, Pose2d goal) {
    var timed = timeLiveGoal(raw, start, velocity, goal);

    if (!validTrajectory(timed.path(), start, goal, map::isSegmentFree)) {
      return Optional.empty();
    }

    return Optional.of(TrajectorySegment.liveGoal(timed, goal, model.limits()));
  }

  TrajectorySegment validateAllAndBuildFirst(
      GatePathBuilder path, Pose2d start, ChassisVelocities velocity) {
    TrajectorySegment first = null;
    double budget = 0;

    for (var section : path.sections()) {
      var points = section.newPoints(start);

      if (points.size() < 3 || !path.canTraverse(start.getTranslation(), points.get(1).position)) {
        throw new IllegalArgumentException("join");
      }

      var stop = section.finish();
      var timed = timeSection(points, start, velocity, stop);

      if (!validTrajectory(timed.path(), start, stop.pose(), path::canTraverse)
          || !respectsSegmentLimits(timed.path(), points)) {
        throw new IllegalArgumentException("invalid trajectory at " + section.stopNumber());
      }

      // 每段都要付出一次停稳时间。预检的后续段不能用于停车后的再出发。
      var gates = section.buildGates(timed.path());
      budget += timed.path().getTotalTimeSeconds() + SETTLE_STABLE_SECONDS;

      if (budget > model.budgetSeconds()) {
        throw new IllegalArgumentException("route duration");
      }

      if (first == null) {
        first = TrajectorySegment.segmentGoal(timed, gates, path.goal());
      }

      start = stop.pose();
      velocity = new ChassisVelocities();
    }

    if (first == null) {
      throw new IllegalStateException("no final gate");
    }

    return first;
  }

  // 预热也会调用。只有 buildLiveGoal 验完全程后，单目标才可交给命令。
  Timed timeLiveGoal(Translation2d[] raw, Pose2d start, ChassisVelocities velocity, Pose2d goal) {
    var positions = raw.clone();
    positions[0] = start.getTranslation();
    var points = smoothIfClear(positions, map);
    var profile = new SpeedProfile(points, velocity, goal.getRotation(), model);

    profile.limitForBrakingAndTurns();
    profile.limitForAcceleration();
    profile.reduceSpeedPeaks();

    return new Timed(profile.generate(start.getRotation()), Optional.empty());
  }

  // 余段预检共用本方法。停车后须按实测重建，不能沿用预检结果。
  Timed timeSection(List<PathPoint> points, Pose2d start, ChassisVelocities velocity, Point stop) {
    var profile = new SpeedProfile(points, velocity, stop.pose().getRotation(), model);
    profile.limitForBrakingAndTurns();
    var path = profile.generate(start.getRotation());

    if (stop.extraTurns() == 0) {
      return new Timed(path, Optional.empty());
    }

    var spin = solveSpin(path.getTotalTimeSeconds(), start, stop);
    applyAndCheckWheelSpeeds(path, spin);
    return new Timed(path, Optional.of(spin));
  }

  private boolean validTrajectory(
      PathPlannerTrajectory trajectory,
      Pose2d pose,
      Pose2d goal,
      BiPredicate<Translation2d, Translation2d> allowed) {
    double lastTime = -1;
    var previous = pose.getTranslation();

    for (var state : trajectory.getStates()) {
      if (!Double.isFinite(state.timeSeconds)
          || state.timeSeconds <= lastTime
          || !Double.isFinite(state.pose.getRotation().getRadians())
          || !Double.isFinite(state.fieldSpeeds.vx)
          || !Double.isFinite(state.fieldSpeeds.vy)
          || !Double.isFinite(state.fieldSpeeds.omega)
          || !Double.isFinite(state.linearVelocity)
          || !allowed.test(previous, state.pose.getTranslation())) {
        return false;
      }

      lastTime = state.timeSeconds;
      previous = state.pose.getTranslation();
    }

    // 末样本仍可能与真终点有间隙，走完全部状态后还要查这条短线。
    var last = trajectory.getEndState().pose;
    return lastTime > 0
        && trajectory.getInitialPose().equals(pose)
        && previous.getDistance(goal.getTranslation()) <= GOAL_TOLERANCE_METERS
        && Math.abs(last.getRotation().minus(goal.getRotation()).getRadians()) <= 1e-6
        && allowed.test(previous, goal.getTranslation());
  }

  private boolean respectsSegmentLimits(PathPlannerTrajectory trajectory, List<PathPoint> points) {
    var states = trajectory.getStates();

    if (states.size() != points.size()) {
      return false;
    }

    for (int i = 1; i < states.size(); i++) {
      var previous = states.get(i - 1);
      var current = states.get(i);
      var limit = points.get(i).constraints;
      double seconds = current.timeSeconds - previous.timeSeconds;

      if (current.linearVelocity > limit.maxVelocityMPS() + 1e-6
          || Math.abs(current.fieldSpeeds.omega) > limit.maxAngularVelocityRadPerSec() + 1e-6) {
        return false;
      }
      if (limit.maxAccelerationMPSSq() < model.limits().maxAccelerationMPSSq()
          && Math.abs(current.linearVelocity - previous.linearVelocity)
              > limit.maxAccelerationMPSSq() * seconds + 1e-6) {
        return false;
      }
    }

    return true;
  }

  // 编辑器的终点角可显式包含整圈。只在这种情况下按本段总时长解梯形角速度，
  // 平移沿用库的原始时间表，门与跟随器共用同一组朝向和角速度。
  private DoubleFunction<State> solveSpin(double time, Pose2d start, Point finish) {
    double goal = finish.pose().getRotation().getRadians() + 2 * Math.PI * finish.extraTurns();
    double initial = start.getRotation().getRadians();
    double distance = Math.abs(goal - initial);

    // 平移到站前预留两个航向响应时间，给实际角速度回零留出余量。
    double duration = time - 2 / model.gains().kpHeading();

    if (duration <= 0) {
      throw new IllegalArgumentException("rotation time");
    }

    double accel =
        Math.min(model.headingAcceleration(), model.limits().maxAngularAccelerationRadPerSecSq());

    // 梯形角速度曲线的面积就是转角。若整个时段都用来加速、减速仍转不够，判别式就为负。
    double discriminant = duration * duration - 4 * distance / accel;

    if (discriminant < 0) {
      throw new IllegalArgumentException("angular acceleration");
    }

    double peak = 2 * distance / (duration + Math.sqrt(discriminant));

    if (peak > model.limits().maxAngularVelocityRadPerSec()) {
      throw new IllegalArgumentException("omega");
    }

    var profile = new TrapezoidProfile(new Constraints(peak, accel));
    var begin = new State(initial, 0);
    var end = new State(goal, 0);

    return t -> profile.calculate(t, begin, end);
  }

  private void applyAndCheckWheelSpeeds(
      PathPlannerTrajectory trajectory, DoubleFunction<State> spin) {
    for (var state : trajectory.getStates()) {
      var angle = spin.apply(state.timeSeconds);
      state.pose = new Pose2d(state.pose.getTranslation(), new Rotation2d(angle.position));
      state.fieldSpeeds.omega = angle.velocity;
      var robot = state.fieldSpeeds.toRobotRelative(state.pose.getRotation());

      for (var module : model.config().toSwerveModuleStates(robot)) {
        if (Math.abs(module.velocity) > model.config().moduleConfig.maxDriveVelocityMPS) {
          throw new IllegalArgumentException("combined wheel speed");
        }
      }
    }
  }

  private List<PathPoint> smoothIfClear(Translation2d[] positions, NavigationGrid map) {
    int last = positions.length - 1;
    double[] distance = new double[positions.length];

    for (int i = 1; i <= last; i++) {
      distance[i] = distance[i - 1] + positions[i].getDistance(positions[i - 1]);
    }

    // 按路程等距采样，让平滑窗口在原本疏密不同的路段覆盖相近的实际距离。
    double step = distance[last] / last;
    var uniform = resampleByDistance(positions, distance, step);
    int radius = (int) Math.round(2 * model.config().modulePivotDistance[0] / step);

    // 平滑会切弯。包括终点接线在内，任一段退化或碰障就退回整条原折线。
    var points = new ArrayList<PathPoint>(positions.length);
    points.add(new PathPoint(positions[0], null, goalLimits));

    for (int i = 1; i <= last; i++) {
      var position = averagePosition(uniform, i, radius);
      var previous = points.getLast().position;

      if (previous.getDistance(position) < 1e-6 || !map.isSegmentFree(previous, position)) {
        points.clear();

        for (var original : positions) {
          points.add(new PathPoint(original, null, goalLimits));
        }

        break;
      }

      points.add(new PathPoint(position, null, goalLimits));
    }

    return points;
  }

  private static Translation2d[] resampleByDistance(
      Translation2d[] positions, double[] distance, double step) {
    var uniform = new Translation2d[positions.length];
    int last = positions.length - 1;
    uniform[0] = positions[0];
    uniform[last] = positions[last];
    int end = 1;

    for (int i = 1; i < last; i++) {
      double target = i * step;

      while (distance[end] < target) {
        end++;
      }

      double fraction = (target - distance[end - 1]) / (distance[end] - distance[end - 1]);
      uniform[i] = positions[end - 1].interpolate(positions[end], fraction);
    }

    return uniform;
  }

  // 两端对称缩窗。保持从中心向外的加法顺序，避免改变回放结果。
  private static Translation2d averagePosition(Translation2d[] samples, int i, int radius) {
    int span = Math.min(radius, Math.min(i, samples.length - 1 - i));
    double x = samples[i].getX();
    double y = samples[i].getY();

    for (int j = 1; j <= span; j++) {
      x = x + samples[i - j].getX() + samples[i + j].getX();
      y = y + samples[i - j].getY() + samples[i + j].getY();
    }

    return new Translation2d(x, y).div(2 * span + 1);
  }
}
