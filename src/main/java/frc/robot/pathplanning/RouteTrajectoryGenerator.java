// 把已核准的单目标折线或带门区间变成 PathPlanner 时间轨迹。
// 单目标可以修圆，带门区间保留切向、朝向与逐点约束。这里不持有搜索或跟随进度。
package frc.robot.pathplanning;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import frc.robot.field.FieldAssembly.Grid;
import frc.robot.pathplanning.RoutePlanner.Point;
import frc.robot.subsystems.drive.Drive;
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleFunction;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.trajectory.TrapezoidProfile.Constraints;
import org.wpilib.math.trajectory.TrapezoidProfile.State;

final class RouteTrajectoryGenerator {
  private final RobotConfig config;
  private final PathConstraints limits;
  private final PathConstraints goalLimits;
  private final double steerRate;

  RouteTrajectoryGenerator(RobotConfig config, PathConstraints limits, double steerRate) {
    this.config = config;
    this.limits = limits;
    goalLimits = TrajectoryConstants.goalTrackingLimits(limits, config);
    this.steerRate = steerRate;
  }

  PathPlannerTrajectory generateLiveTrajectory(
      Translation2d[] candidate, Pose2d start, ChassisVelocities velocity, Pose2d goal, Grid map) {
    // 日志保留原候选。接入实测起点的线段已在候选检查中通过。
    var positions = candidate.clone();
    positions[0] = start.getTranslation();
    var points = smoothIfClear(positions, map);
    return new TrajectoryPipeline(points, velocity, goal.getRotation())
        .limitForBrakingAndTurns()
        .limitForAcceleration()
        .reduceSpeedPeaks()
        .generate(start.getRotation());
  }

  PathPlannerTrajectory generateSegmentTrajectory(
      List<PathPoint> points, Pose2d start, ChassisVelocities velocity, Rotation2d endHeading) {
    return new TrajectoryPipeline(points, velocity, endHeading)
        .limitForBrakingAndTurns()
        .generate(start.getRotation());
  }

  // 编辑器的终点角可显式包含整圈。只在这种情况下按本段总时长解梯形角速度，
  // 平移沿用库的原始时间表，门与跟随器共用同一组朝向和角速度。
  DoubleFunction<State> applySpinProfile(
      PathPlannerTrajectory trajectory, Pose2d start, Point finish) {
    if (finish.extraTurns() == 0) return null;
    double goal = finish.pose().getRotation().getRadians() + 2 * Math.PI * finish.extraTurns();
    double initial = start.getRotation().getRadians();
    double distance = Math.abs(goal - initial);
    // 平移到站前预留两个航向响应时间，给实际角速度回零留出余量。
    double duration = trajectory.getTotalTimeSeconds() - 2 / Drive.HEADING_KP;
    if (duration <= 0) throw new IllegalArgumentException("rotation time");
    double accel = Math.min(Drive.HEADING_ACCELERATION, limits.maxAngularAccelerationRadPerSecSq());
    double discriminant = duration * duration - 4 * distance / accel;
    if (discriminant < 0) throw new IllegalArgumentException("angular acceleration");
    double peak = 2 * distance / (duration + Math.sqrt(discriminant));
    if (peak > limits.maxAngularVelocityRadPerSec()) throw new IllegalArgumentException("omega");
    var profile = new TrapezoidProfile(new Constraints(peak, accel));
    var begin = new State(initial, 0);
    var end = new State(goal, 0);
    DoubleFunction<State> spin = t -> profile.calculate(t, begin, end);
    for (var state : trajectory.getStates()) {
      var angle = spin.apply(state.timeSeconds);
      state.pose = new Pose2d(state.pose.getTranslation(), new Rotation2d(angle.position));
      state.fieldSpeeds.omega = angle.velocity;
      var robot = state.fieldSpeeds.toRobotRelative(state.pose.getRotation());
      for (var module : config.toSwerveModuleStates(robot)) {
        if (Math.abs(module.velocity) > config.moduleConfig.maxDriveVelocityMPS)
          throw new IllegalArgumentException("combined wheel speed");
      }
    }
    return spin;
  }

  private List<PathPoint> smoothIfClear(Translation2d[] positions, Grid map) {
    int last = positions.length - 1;
    double[] distance = new double[positions.length];
    for (int i = 1; i <= last; i++) {
      distance[i] = distance[i - 1] + positions[i].getDistance(positions[i - 1]);
    }
    double step = distance[last] / last;
    var uniform = resampleByDistance(positions, distance, step);
    int radius = (int) Math.round(2 * config.modulePivotDistance[0] / step);

    // 平滑会切弯。包括终点接线在内，任一段退化或碰障就退回整条原折线。
    var points = new ArrayList<PathPoint>(positions.length);
    points.add(new PathPoint(positions[0], null, goalLimits));
    for (int i = 1; i <= last; i++) {
      var position = averagePosition(uniform, i, radius);
      var previous = points.getLast().position;
      if (previous.getDistance(position) < 1e-6 || !map.isSegmentFree(previous, position)) {
        points.clear();
        for (var original : positions) points.add(new PathPoint(original, null, goalLimits));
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
      while (distance[end] < target) end++;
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

  private static double[] calculateCurvatures(List<PathPoint> points) {
    double[] curvature = new double[points.size()];
    for (int i = 1; i < points.size() - 1; i++) {
      var before = points.get(i - 1).position;
      var position = points.get(i).position;
      var after = points.get(i + 1).position;
      var entering = position.minus(before).getAngle().orElseThrow();
      var leaving = after.minus(position).getAngle().orElseThrow();
      double turn = leaving.minus(entering).getRadians();
      curvature[i] = 2 * Math.abs(Math.sin(turn)) / before.getDistance(after);
    }
    return curvature;
  }

  // 两个方向共用相邻点的已知速度。解 (κv²)² + ((v² - 已知速度²) / 2s)² ≤ a²。
  private static double reachableSpeed(
      double limit, double adjacentSpeed, double distance, double curvature, double accel) {
    if (!(limit > adjacentSpeed)) return limit;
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
    double reserve = acceleration * TrajectoryConstants.SETTLE_STABLE_SECONDS;
    return Math.sqrt(reserve * reserve + 2 * acceleration * remaining) - reserve;
  }

  // 一次建轨只修改同一组原生点。链中各步只收紧上限，最终由 PathPlanner 定时。
  private final class TrajectoryPipeline {
    private final PathPlannerPath path;
    private final List<PathPoint> points;
    private final ChassisVelocities velocity;
    private final double[] curvature;

    TrajectoryPipeline(List<PathPoint> points, ChassisVelocities velocity, Rotation2d endHeading) {
      path = PathPlannerPath.fromPathPoints(points, limits, new GoalEndState(0, endHeading));
      this.points = path.getAllPathPoints();
      this.velocity = velocity;
      curvature = calculateCurvatures(this.points);
    }

    // 从停车点往回算。转向速度和反馈误差限制弯速，剩余附着力决定入弯前能否刹住。
    private TrajectoryPipeline limitForBrakingAndTurns() {
      double lateral = TrajectoryConstants.trackingAcceleration();
      double remaining = 0;
      double exitSpeed = 0;
      for (int i = points.size() - 2; i > 0; i--) {
        var point = points.get(i);
        double distance = points.get(i + 1).position.getDistance(point.position);
        double accel = point.constraints.maxAccelerationMPSSq();
        remaining += distance;
        point.maxV = Math.min(point.maxV, stoppingSpeed(remaining, accel));
        if (curvature[i] > 0) {
          double turnSpeed = Math.min(Math.sqrt(lateral / curvature[i]), steerRate / curvature[i]);
          point.maxV = Math.min(point.maxV, turnSpeed);
        }
        point.maxV = reachableSpeed(point.maxV, exitSpeed, distance, curvature[i], accel);
        exitSpeed = point.maxV;
      }
      return this;
    }

    // 从实测初速往前算，在削峰前剔除出弯时加不到的速度。
    private TrajectoryPipeline limitForAcceleration() {
      double entrySpeed = Math.hypot(velocity.vx, velocity.vy);
      for (int i = 1; i < points.size() - 1; i++) {
        var point = points.get(i);
        double distance = point.position.getDistance(points.get(i - 1).position);
        double accel = point.constraints.maxAccelerationMPSSq();
        point.maxV = reachableSpeed(point.maxV, entrySpeed, distance, curvature[i], accel);
        entrySpeed = point.maxV;
      }
      return this;
    }

    // 在一个反馈响应时间内平滑 v²，只降低局部峰值，保留制动和转弯上界。
    private TrajectoryPipeline reduceSpeedPeaks() {
      int last = points.size() - 1;
      double[] square = new double[last + 1];
      square[0] = velocity.vx * velocity.vx + velocity.vy * velocity.vy;
      for (int i = 1; i < last; i++) square[i] = points.get(i).maxV * points.get(i).maxV;
      double step = points.getLast().distanceAlongPath / last;
      for (int i = 1; i < last; i++) {
        var point = points.get(i);
        int span = (int) Math.round(point.maxV / Drive.TRANSLATION_KP / step);
        span = Math.min(span, Math.min(i, last - i));
        double sum = square[i];
        for (int j = 1; j <= span; j++) sum += square[i - j] + square[i + j];
        point.maxV = Math.min(point.maxV, Math.sqrt(sum / (2 * span + 1)));
      }
      return this;
    }

    // fromPathPoints 算出弧长和原生曲率限速。时间参数化从 constraints 取限速，
    // 因而要将更低的点速上界写回同一条路径。起步与停车速度由库单独处理。
    private PathPlannerTrajectory generate(Rotation2d heading) {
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
      return path.generateTrajectory(velocity, heading, config);
    }
  }
}
