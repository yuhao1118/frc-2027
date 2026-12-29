// 每次接一门。完整检查一条连接后才追加，失败候选不会改变已接的路径。
// 门序与连接区间一一对应。最后一门是停车终点。
package frc.robot.pathplanning.planner;

import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_ANGLE_RADIANS;
import static frc.robot.pathplanning.planner.GridSearch.MAX_START_DRIFT_METERS;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.path.RotationTarget;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.util.GeometryUtil;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.planner.TrajectorySegment.Gate;
import frc.robot.pathplanning.planner.TrajectorySegment.Kind;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.spline.CubicHermiteSpline;
import org.wpilib.math.spline.SplineHelper;

final class GatePathBuilder {
  private record Leg(int anchor, Rotation2d outgoing, PathConstraints limits) {}

  private final NavigationGrid map;
  private final PathConstraints planning;
  private final PathConstraints execution;
  private final double smoothingDistance;
  private final List<Point> waypoints;
  private final List<PathPoint> points = new ArrayList<>();
  private final List<Leg> legs = new ArrayList<>();
  private CubicHermiteSpline[] directions;

  GatePathBuilder(
      List<Point> waypoints, Translation2d start, TrajectoryConfig model, NavigationGrid map) {
    this.waypoints = waypoints;
    planning = model.goalTrackingLimits();
    execution = model.limits();
    smoothingDistance = model.smoothingDistance();
    this.map = map;
    points.add(new PathPoint(start));
  }

  boolean startStillValid(Pose2d pose) {
    return points.getFirst().position.getDistance(pose.getTranslation()) <= MAX_START_DRIFT_METERS;
  }

  boolean allGatesConnected() {
    return legs.size() == waypoints.size();
  }

  Point goal() {
    return waypoints.getLast();
  }

  Pose2d nextGoal() {
    return waypoints.get(legs.size()).pose();
  }

  Translation2d end() {
    return points.getLast().position;
  }

  // WPILib 按整条门序求连续过点方向，PathPlanner 再用实际搜索结果接入。
  private Rotation2d gateDirection(Translation2d from, Translation2d to, Rotation2d incoming) {
    if (legs.size() + 1 == waypoints.size()) {
      // 末点没有后继点，沿最后一段的弦对称地收尾。
      var chord = to.minus(from).getAngle().orElseThrow();
      return chord.plus(chord.minus(incoming));
    }

    if (legs.isEmpty()) {
      var middle =
          waypoints.subList(0, waypoints.size() - 1).stream()
              .map(point -> point.pose().getTranslation())
              .toArray(Translation2d[]::new);
      var end = goal().pose().getTranslation();
      var approach = end.minus(middle[middle.length - 1]).getAngle().orElseThrow();
      var controls =
          SplineHelper.getCubicControlVectorsFromWaypoints(
              new Pose2d(from, incoming), middle, new Pose2d(end, approach));
      directions = SplineHelper.getCubicSplinesFromControlVectors(controls[0], middle, controls[1]);
    }
    return directions[legs.size()].getPoint(1).orElseThrow().pose.getRotation();
  }

  // AD* 给出绕行点列，不保证进出门的切向。保留绕障的转折，在两端按门向接入。
  boolean append(Translation2d[] candidate) {
    int last = candidate.length - 1;
    var from = candidate[0];
    var to = candidate[last];
    var incoming = candidate[1].minus(from).getAngle().orElseThrow();

    if (!legs.isEmpty()) {
      incoming = legs.getLast().outgoing();
    }

    var outgoing = gateDirection(from, to, incoming);
    var anchors = new ArrayList<Pose2d>();
    anchors.add(new Pose2d(from, incoming));

    // 在门的两端留出转弯空间。保留中间的实际绕行方向，最终逐边检查曲线。
    for (int i = 1; i < last; i++) {
      var position = candidate[i];

      if (position.getDistance(from) < smoothingDistance
          || position.getDistance(to) < smoothingDistance) {
        continue;
      }

      var tangent = candidate[i + 1].minus(candidate[i - 1]).getAngle().orElseThrow();
      anchors.add(new Pose2d(position, tangent));
    }

    anchors.add(new Pose2d(to, outgoing));
    // 原生路径默认约每 20 cm 取一点，大于过点容差。用同一条原生曲线加密采样并保留锚点。
    var curve = PathPlannerPath.waypointsFromPoses(anchors);
    var positions = new ArrayList<Translation2d>();
    positions.add(from);
    for (int i = 1; i < curve.size(); i++) {
      var a = curve.get(i - 1);
      var b = curve.get(i);
      double chord = a.anchor().getDistance(b.anchor());
      int count = (int) Math.ceil(2 * chord / TrajectoryConfig.PASS_TOLERANCE_METERS);
      for (int j = 1; j < count; j++) {
        double fraction = (double) j / count;
        var point =
            GeometryUtil.cubicLerp(
                a.anchor(), a.nextControl(), b.prevControl(), b.anchor(), fraction);
        positions.add(point);
      }
      positions.add(b.anchor());
    }
    return appendIfValid(positions, outgoing);
  }

  // 先完整检查，再一次写入原生点列。失败候选不留下任何部分路径。
  private boolean appendIfValid(List<Translation2d> positions, Rotation2d outgoing) {
    Rotation2d previous = null;

    if (!legs.isEmpty()) {
      previous = legs.getLast().outgoing();
    }

    for (int i = 1; i < positions.size(); i++) {
      var from = positions.get(i - 1);
      var to = positions.get(i);
      var delta = to.minus(from);

      if (delta.getNorm() < 1e-6 || !map.isSegmentFree(from, to)) {
        return false;
      }

      var direction = delta.getAngle().orElseThrow();

      if (previous != null && Math.abs(direction.minus(previous).getRadians()) > Math.PI / 4) {
        return false;
      }

      previous = direction;
    }

    if (Math.abs(previous.minus(outgoing).getRadians()) > .35) {
      return false;
    }

    int index = legs.size();
    var gate = waypoints.get(index);
    var prior = waypoints.get(Math.max(0, index - 1));
    // 建轨给纠偏留出余量。实际跟随可用到底盘上限，两者都服从编辑的区间约束。
    double speed = Math.min(prior.maxSpeed(), gate.maxSpeed());
    double acceleration = Math.min(prior.maxAccel(), gate.maxAccel());
    var constraints = intervalLimits(planning, speed, acceleration);

    for (int i = 1; i < positions.size(); i++) {
      points.add(new PathPoint(positions.get(i), null, constraints));
    }

    if (gate.face()) {
      points.getLast().rotationTarget = new RotationTarget(index, gate.pose().getRotation());
    }

    var executionLimits = intervalLimits(execution, speed, acceleration);
    legs.add(new Leg(points.size() - 1, outgoing, executionLimits));
    return true;
  }

  private static PathConstraints intervalLimits(
      PathConstraints limits, double speed, double acceleration) {
    return new PathConstraints(
        Math.min(limits.maxVelocityMPS(), speed),
        Math.min(limits.maxAccelerationMPSSq(), acceleration),
        limits.maxAngularVelocityRadPerSec(),
        limits.maxAngularAccelerationRadPerSecSq());
  }

  // 等路期间车可能滑动。只复核随实测起点改变的首边和第一个转角。
  List<PathPoint> pointsFrom(Pose2d measured) {
    if (points.size() < 3) {
      throw new IllegalArgumentException("join");
    }

    var origin = measured.getTranslation();

    if (!origin.equals(points.getFirst().position)) {
      var first = points.get(1).position;
      var incoming = first.minus(origin).getAngle().orElseThrow();
      var outgoing = points.get(2).position.minus(first).getAngle().orElseThrow();

      if (!map.isSegmentFree(origin, first)
          || Math.abs(incoming.minus(outgoing).getRadians()) > Math.PI / 4) {
        throw new IllegalArgumentException("start moved");
      }

      points.set(0, new PathPoint(origin));
    }

    return points;
  }

  // 门在点列中的下标不随定时改变。直接从对应的 PathPlanner 状态读取通过时刻。
  List<Gate> buildGates(PathPlannerTrajectory path) {
    var gates = new ArrayList<Gate>();

    for (var leg : legs) {
      int index = gates.size();
      int number = index + 1;
      var target = waypoints.get(index);
      var state = path.getState(leg.anchor());

      var kind = Kind.PASS;
      if (target.face()) {
        double error = state.pose.getRotation().minus(target.pose().getRotation()).getRadians();
        if (Math.abs(error) > SETTLE_ANGLE_RADIANS) {
          throw new IllegalArgumentException("heading " + number);
        }
        kind = Kind.PASS_WITH_HEADING;
      }

      if (number == waypoints.size()) {
        kind = Kind.SETTLE;
      } else if (state.linearVelocity <= .1) {
        throw new IllegalArgumentException("stopped at pass " + number);
      }

      gates.add(
          new Gate(number, state.timeSeconds, target.pose(), kind, leg.limits(), leg.outgoing()));
    }

    return gates;
  }
}
