// 为已确认通行的点列分配速度与时间。两种路线共用制动和弯速，只给单点削峰。
// PathPlanner 插值固定点之间的车头角，同时为平移和旋转定时。
package frc.robot.pathplanning.planner;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.util.GeometryUtil;
import frc.robot.pathplanning.input.TrajectoryConfig;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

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
    var trajectory = generate(path, start, velocity);

    return TrajectorySegment.liveGoal(trajectory, goal, model.limits());
  }

  TrajectorySegment buildGatedTrajectory(
      GatePathBuilder path, Pose2d start, ChassisVelocities velocity) {
    var points = path.pointsFrom(start);
    limitHeadingReversals(points, start.getRotation());
    var limited = limitForBrakingAndTurns(points, path.goal().pose().getRotation());
    var trajectory = generate(limited, start, velocity);

    // 只有编辑器另设的区间加速度需要复核。原生正反向定时均已按每点约束限速。
    var states = trajectory.getStates();

    for (int i = 1; i < states.size(); i++) {
      double accel = points.get(i).constraints.maxAccelerationMPSSq();

      if (accel >= model.limits().maxAccelerationMPSSq()) {
        continue;
      }

      var previous = states.get(i - 1);
      var current = states.get(i);
      double seconds = current.timeSeconds - previous.timeSeconds;

      if (Math.abs(current.linearVelocity - previous.linearVelocity) > accel * seconds + 1e-6) {
        throw new IllegalArgumentException("segment acceleration");
      }
    }

    return new TrajectorySegment(path.buildGates(trajectory), trajectory);
  }

  // 车头要在该点掉转旋转方向。把一个闭环响应时间内的行程限制在过点容差内。
  private static void limitHeadingReversals(List<PathPoint> points, Rotation2d heading) {
    var previous = points.getFirst();
    double turn = 0;
    for (var point : points) {
      if (point.rotationTarget == null) {
        continue;
      }
      var target = point.rotationTarget.rotation();
      double next = target.minus(heading).getRadians();
      if (turn * next < 0) {
        limitSpeed(previous, TrajectoryConfig.PASS_TOLERANCE_METERS * TrajectoryConfig.HEADING_KP);
      }
      previous = point;
      heading = target;
      turn = next;
    }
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
      int span = (int) Math.round(point.maxV / TrajectoryConfig.TRANSLATION_KP / step);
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
  private PathPlannerTrajectory generate(
      PathPlannerPath path, Pose2d start, ChassisVelocities velocity) {
    var trajectory = path.generateTrajectory(velocity, start.getRotation(), model.config());
    double previous = -1;

    for (var state : trajectory.getStates()) {
      boolean forward = Double.isFinite(state.timeSeconds) && state.timeSeconds > previous;
      boolean finiteSpeed =
          Double.isFinite(state.linearVelocity) && Double.isFinite(state.fieldSpeeds.omega);

      if (!forward || !finiteSpeed) {
        throw new IllegalArgumentException("invalid trajectory timing or speed");
      }

      previous = state.timeSeconds;
    }
    return trajectory;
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
