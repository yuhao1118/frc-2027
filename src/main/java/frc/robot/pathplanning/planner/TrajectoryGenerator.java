// 为已确认通行的点列分配速度与时间。两种路线共用制动和弯速，只给单点削峰。
// PathPlanner 生成时间轨迹。额外整圈按本段时长解算，并核实平移与旋转合成后的轮速。
package frc.robot.pathplanning.planner;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.util.GeometryUtil;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.input.TrajectoryConfig;
import java.util.List;
import java.util.function.DoubleFunction;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.trajectory.TrapezoidProfile.Constraints;
import org.wpilib.math.trajectory.TrapezoidProfile.State;

final class TrajectoryGenerator {
  private final TrajectoryConfig model;

  TrajectoryGenerator(TrajectoryConfig model) {
    this.model = model;
  }

  // 两种定时都保留输入节点。只有单点需要削掉连续弯道之间的速度尖峰。
  TrajectorySegment buildLiveGoal(
      List<PathPoint> points, Pose2d start, ChassisVelocities velocity, Pose2d goal) {
    var path = limitForBrakingAndTurns(points, goal.getRotation());
    reduceSpeedPeaks(points, velocity);
    var trajectory = path.generateTrajectory(velocity, start.getRotation(), model.config());

    if (!validTiming(trajectory)) {
      return null;
    }

    return TrajectorySegment.liveGoal(trajectory, goal, model.limits());
  }

  TrajectorySegment buildSegmentGoal(
      GatePathBuilder path, Pose2d start, ChassisVelocities velocity) {
    var points = path.pointsFrom(start);
    var stop = path.finish();
    var limited = limitForBrakingAndTurns(points, stop.pose().getRotation());
    var trajectory = limited.generateTrajectory(velocity, start.getRotation(), model.config());

    DoubleFunction<State> spin = null;

    if (stop.extraTurns() != 0) {
      spin = solveSpin(trajectory.getTotalTimeSeconds(), start, stop);
      applyAndCheckWheelSpeeds(trajectory, spin);
    }

    if (!validTiming(trajectory) || !respectsSegmentLimits(trajectory, points)) {
      throw new IllegalArgumentException("invalid segment");
    }

    return new TrajectorySegment(path.buildGates(trajectory), trajectory, spin);
  }

  // 从停车点往回算。下一点的限速收紧后，这一段也可能要提前减速。
  private PathPlannerPath limitForBrakingAndTurns(List<PathPoint> points, Rotation2d endHeading) {
    var path =
        PathPlannerPath.fromPathPoints(points, model.limits(), new GoalEndState(0, endHeading));

    // PathPlanner 已算出各点的弧长与初始限速，并把停车点的 maxV 设为 0。
    double length = points.getLast().distanceAlongPath;

    for (int i = points.size() - 2; i > 0; i--) {
      var point = points.get(i);
      var next = points.get(i + 1);
      double radius =
          GeometryUtil.calculateRadius(points.get(i - 1).position, point.position, next.position);
      double curvature = 1 / Math.abs(radius);
      double distance = next.distanceAlongPath - point.distanceAlongPath;
      double remaining = length - point.distanceAlongPath;
      double accel = point.constraints.maxAccelerationMPSSq();
      double cap = Math.min(point.maxV, stoppingSpeed(remaining, accel));

      // 弯速同时受向心加速度 v²κ 和轮组转向速率 vκ 限制。直线的曲率为零。
      if (curvature > 0) {
        cap = Math.min(cap, Math.sqrt(model.trackingAcceleration() / curvature));
        cap = Math.min(cap, model.steerRate() / curvature);
      }

      point.maxV = reachableSpeed(cap, next.maxV, distance, curvature, accel);
      limitSpeed(point, point.maxV);
    }

    return path;
  }

  // PathPlanner 定时读 constraints。maxV 保留反推值，平滑时每个窗口都读同一组上界。
  private static void limitSpeed(PathPoint point, double speed) {
    var limit = point.constraints;

    if (speed < limit.maxVelocityMPS()) {
      point.constraints =
          new PathConstraints(
              speed,
              limit.maxAccelerationMPSSq(),
              limit.maxAngularVelocityRadPerSec(),
              limit.maxAngularAccelerationRadPerSecSq());
    }
  }

  // 在一个反馈响应时间内平滑 v²，只降低两弯之间的尖峰。
  private void reduceSpeedPeaks(List<PathPoint> points, ChassisVelocities velocity) {
    int last = points.size() - 1;
    double step = points.getLast().distanceAlongPath / last;
    points.getFirst().maxV = Math.hypot(velocity.vx, velocity.vy);

    for (int i = 1; i < last; i++) {
      var point = points.get(i);
      int span = (int) Math.round(point.maxV / model.kpXy() / step);
      span = Math.min(span, Math.min(i, last - i));
      double sum = point.maxV * point.maxV;

      for (int j = 1; j <= span; j++) {
        double left = points.get(i - j).maxV;
        double right = points.get(i + j).maxV;
        sum += left * left + right * right;
      }

      limitSpeed(point, Math.sqrt(sum / (2 * span + 1)));
    }
  }

  // 库在相邻点都停住时会返回重复时间。这样的轨迹不能按时间采样。
  private static boolean validTiming(PathPlannerTrajectory trajectory) {
    double previous = -1;

    for (var state : trajectory.getStates()) {
      if (!Double.isFinite(state.timeSeconds)
          || state.timeSeconds <= previous
          || !Double.isFinite(state.linearVelocity)
          || !Double.isFinite(state.fieldSpeeds.omega)) {
        return false;
      }

      previous = state.timeSeconds;
    }

    return previous > 0;
  }

  private boolean respectsSegmentLimits(PathPlannerTrajectory trajectory, List<PathPoint> points) {
    var states = trajectory.getStates();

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
    double duration = time - 2 / model.kpHeading();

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

  // 向心和切向加速度合成后不能超过 a。由相邻点速度 u、间距 s 和曲率 κ 求最大速度 v。
  // (κv²)² + ((v² − u²) / (2s))² ≤ a²。
  private static double reachableSpeed(
      double limit, double adjacentSpeed, double distance, double curvature, double accel) {
    if (limit <= adjacentSpeed) {
      return limit;
    }

    double adjacentSquared = adjacentSpeed * adjacentSpeed;
    double twiceDistance = 2 * distance;
    double bend = curvature * twiceDistance;
    double available = twiceDistance * accel;
    double root =
        (1 + bend * bend) * available * available - bend * bend * adjacentSquared * adjacentSquared;
    double allowed = (adjacentSquared + Math.sqrt(Math.max(0, root))) / (1 + bend * bend);

    return Math.min(limit, Math.sqrt(allowed));
  }

  // 终点前给制动响应留一个停车观察窗口。解 v²/(2a) + vT ≤ 剩余弧长，
  // 只在停车距离不足时提前减速，普通经过门不额外停车。
  static double stoppingSpeed(double remaining, double acceleration) {
    double reserve = acceleration * TrajectoryConfig.SETTLE_STABLE_SECONDS;
    return Math.sqrt(reserve * reserve + 2 * acceleration * remaining) - reserve;
  }
}
