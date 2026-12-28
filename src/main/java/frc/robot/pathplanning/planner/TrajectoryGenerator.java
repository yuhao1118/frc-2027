// 把搜索得到的单目标折线或带门区间变成 PathPlanner 时间轨迹。
// 单目标可以修圆，带门区间保留切向、朝向与逐点约束。这里不持有搜索或跟随进度。
package frc.robot.pathplanning.planner;

import static frc.robot.pathplanning.input.TrajectoryConfig.GOAL_TOLERANCE_METERS;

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
import java.util.function.DoubleFunction;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.InterpolatingTreeMap;
import org.wpilib.math.interpolation.InverseInterpolator;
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
    var positions = raw.clone();
    positions[0] = start.getTranslation();
    var points = smooth(positions);

    if (!clear(points)) {
      points.clear();

      for (var position : positions) {
        points.add(new PathPoint(position, null, goalLimits));
      }

      if (!clear(points)) {
        return Optional.empty();
      }
    }

    var last = points.getLast().position;
    var end = goal.getTranslation();

    if (!last.equals(end) && !map.isSegmentFree(last, end)) {
      return Optional.empty();
    }

    var timed = timeLiveGoal(points, start, velocity, goal);

    if (!validTrajectory(timed.path(), start, goal)) {
      return Optional.empty();
    }

    return Optional.of(TrajectorySegment.liveGoal(timed, goal, model.limits()));
  }

  TrajectorySegment buildSegmentGoal(
      GatePathBuilder path, Pose2d start, ChassisVelocities velocity) {
    var points = path.newPoints(start);
    var stop = path.finish();
    var timed = timeSection(points, start, velocity, stop);

    if (!validTrajectory(timed.path(), start, stop.pose())
        || !respectsSegmentLimits(timed.path(), points)) {
      throw new IllegalArgumentException("invalid segment");
    }

    return TrajectorySegment.segmentGoal(timed, path.buildGates(timed.path()));
  }

  // 两种定时都保留输入节点的位置，通行检查已在最终几何确定后完成。
  Timed timeLiveGoal(
      List<PathPoint> points, Pose2d start, ChassisVelocities velocity, Pose2d goal) {
    var profile = new SpeedProfile(points, velocity, goal.getRotation(), model);

    profile.limitForBrakingAndTurns();
    profile.reduceSpeedPeaks();
    return new Timed(profile.generate(start.getRotation()), Optional.empty());
  }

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

  private boolean validTrajectory(PathPlannerTrajectory trajectory, Pose2d pose, Pose2d goal) {
    double lastTime = -1;

    for (var state : trajectory.getStates()) {
      if (!Double.isFinite(state.timeSeconds)
          || state.timeSeconds <= lastTime
          || !Double.isFinite(state.pose.getRotation().getRadians())
          || !Double.isFinite(state.fieldSpeeds.vx)
          || !Double.isFinite(state.fieldSpeeds.vy)
          || !Double.isFinite(state.fieldSpeeds.omega)
          || !Double.isFinite(state.linearVelocity)
          || !Double.isFinite(state.pose.getX())
          || !Double.isFinite(state.pose.getY())) {
        return false;
      }

      lastTime = state.timeSeconds;
    }

    var last = trajectory.getEndState().pose;
    return lastTime > 0
        && trajectory.getInitialPose().equals(pose)
        && last.getTranslation().getDistance(goal.getTranslation()) <= GOAL_TOLERANCE_METERS
        && Math.abs(last.getRotation().minus(goal.getRotation()).getRadians()) <= 1e-6;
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

  private boolean clear(List<PathPoint> points) {
    for (int i = 1; i < points.size(); i++) {
      var a = points.get(i - 1).position;
      var b = points.get(i).position;

      if (a.getDistance(b) < 1e-6 || !map.isSegmentFree(a, b)) {
        return false;
      }
    }

    return true;
  }

  List<PathPoint> smooth(Translation2d[] positions) {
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
    int radius = (int) Math.round(2 * model.config().modulePivotDistance[0] / step);
    var uniform = positions.clone();

    for (int i = 1; i < last; i++) {
      uniform[i] = alongPath.get(i * step);
    }

    var points = new ArrayList<PathPoint>(positions.length);
    points.add(new PathPoint(positions[0], null, goalLimits));

    for (int i = 1; i <= last; i++) {
      int span = Math.min(radius, Math.min(i, last - i));
      var sum = uniform[i];

      for (int j = 1; j <= span; j++) {
        sum = sum.plus(uniform[i - j]).plus(uniform[i + j]);
      }

      var position = sum.div(2 * span + 1);
      points.add(new PathPoint(position, null, goalLimits));
    }

    return points;
  }
}
