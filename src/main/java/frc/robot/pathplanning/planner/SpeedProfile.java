// 只调整同一条路径上各点的速度上界。末端反推制动，单目标再削峰。
// 沿路径的加速度和时间参数化由 PathPlanner 处理。
package frc.robot.pathplanning.planner;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.util.GeometryUtil;
import frc.robot.pathplanning.input.TrajectoryConfig;
import java.util.List;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

final class SpeedProfile {
  private final TrajectoryConfig model;
  private final PathPlannerPath path;
  private final List<PathPoint> points;
  private final ChassisVelocities velocity;

  SpeedProfile(
      List<PathPoint> points,
      ChassisVelocities velocity,
      Rotation2d endHeading,
      TrajectoryConfig model) {
    this.model = model;
    path = PathPlannerPath.fromPathPoints(points, model.limits(), new GoalEndState(0, endHeading));
    this.points = path.getAllPathPoints();
    this.velocity = velocity;
  }

  // 从停车点往回算。下一点的限速收紧后，这一段也可能要提前减速。
  void limitForBrakingAndTurns() {
    double length = points.getLast().distanceAlongPath;
    double exitSpeed = 0;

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
      cap = Math.min(cap, turnSpeed(curvature));
      point.maxV = reachableSpeed(cap, exitSpeed, distance, curvature, accel);
      exitSpeed = point.maxV;
    }
  }

  private double turnSpeed(double curvature) {
    if (curvature == 0) {
      return Double.POSITIVE_INFINITY;
    }

    // 速度为 v、曲率为 κ 时，向心加速度是 v²κ。用路径方向的变化率 vκ 估算轮组转向需求。
    return Math.min(
        Math.sqrt(model.trackingAcceleration() / curvature), model.steerRate() / curvature);
  }

  // 在一个反馈响应时间内平滑 v²，只降低局部峰值，保留制动和转弯上界。
  void reduceSpeedPeaks() {
    int last = points.size() - 1;
    double[] square = new double[last + 1];
    square[0] = velocity.vx * velocity.vx + velocity.vy * velocity.vy;

    for (int i = 1; i < last; i++) {
      square[i] = points.get(i).maxV * points.get(i).maxV;
    }

    double step = points.getLast().distanceAlongPath / last;

    for (int i = 1; i < last; i++) {
      var point = points.get(i);
      int span = (int) Math.round(point.maxV / model.gains().kpXy() / step);
      span = Math.min(span, Math.min(i, last - i));
      double sum = square[i];

      for (int j = 1; j <= span; j++) {
        sum += square[i - j] + square[i + j];
      }

      point.maxV = Math.min(point.maxV, Math.sqrt(sum / (2 * span + 1)));
    }
  }

  // fromPathPoints 算出弧长和原生曲率限速。时间参数化从 constraints 取限速，
  // 因而要将更低的点速上界写回同一条路径。起步与停车速度由库单独处理。
  PathPlannerTrajectory generate(Rotation2d heading) {
    for (int i = 1; i < points.size() - 1; i++) {
      var point = points.get(i);
      var limit = point.constraints;

      if (point.maxV < limit.maxVelocityMPS()) {
        point.constraints =
            new PathConstraints(
                point.maxV,
                limit.maxAccelerationMPSSq(),
                limit.maxAngularVelocityRadPerSec(),
                limit.maxAngularAccelerationRadPerSecSq());
      }
    }

    return path.generateTrajectory(velocity, heading, model.config());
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
