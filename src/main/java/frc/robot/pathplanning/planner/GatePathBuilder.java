// 每次接一门。完整检查一条连接后才追加，失败候选不会改变已接的路径。
// 只建到下一停车门。重新出发时，新的起点和速度来自当时的实测值。
package frc.robot.pathplanning.planner;

import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_ANGLE_RADIANS;
import static frc.robot.pathplanning.planner.GridSearch.MAX_START_DRIFT_METERS;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.path.RotationTarget;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.RouteGoal.Point;
import frc.robot.pathplanning.planner.TrajectorySegment.Gate;
import frc.robot.pathplanning.planner.TrajectorySegment.Kind;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

final class GatePathBuilder {
  private record Leg(
      int index, Translation2d[] positions, Rotation2d outgoing, PathConstraints limits) {}

  private final NavigationGrid map;
  private final PathConstraints limits;
  private final RouteGoal goal;
  private final int passedBeforeSegment;
  private final Translation2d start;
  private final List<Leg> legs = new ArrayList<>();
  private int samples = 1;

  GatePathBuilder(
      NavigationGrid map, PathConstraints limits, RouteGoal goal, int passed, Translation2d start) {
    this.map = map;
    this.limits = limits;
    this.goal = goal;
    passedBeforeSegment = passed;
    this.start = start;
  }

  RouteGoal goal() {
    return goal;
  }

  boolean startStillValid(Pose2d pose) {
    return start.getDistance(pose.getTranslation()) <= MAX_START_DRIFT_METERS;
  }

  // 已接好的门数正好是下一门的数组下标，跨停车段仍沿用全程编号。
  int connectedGates() {
    return passedBeforeSegment + legs.size();
  }

  boolean complete() {
    return !legs.isEmpty() && finish().stop();
  }

  Point finish() {
    return goal.points().get(connectedGates() - 1);
  }

  Pose2d nextGoal() {
    return goal.points().get(connectedGates()).pose();
  }

  Translation2d end() {
    if (legs.isEmpty()) {
      return start;
    }

    var positions = legs.getLast().positions();
    return positions[positions.length - 1];
  }

  private Rotation2d incomingTangent() {
    if (legs.isEmpty()) {
      return null;
    }

    return legs.getLast().outgoing();
  }

  private Rotation2d gateTangent(Translation2d from, Translation2d to, Point point) {
    if (!goal.tangents().isEmpty()) {
      return goal.tangents().get(connectedGates());
    }
    if (point.stop()) {
      return to.minus(from).getAngle().orElseThrow();
    }

    var after = goal.points().get(connectedGates() + 1).pose().getTranslation();
    return after.minus(from).getAngle().orElseThrow();
  }

  // 普通门两侧共用切向。路径切向独立于轮组平移时车头的朝向。
  boolean tryDirect() {
    var from = end();
    var point = goal.points().get(connectedGates());
    var to = point.pose().getTranslation();
    double length = from.getDistance(to);

    if (length < .04) {
      return false;
    }

    var incoming = incomingTangent();

    if (incoming == null) {
      incoming = to.minus(from).getAngle().orElseThrow();
    }

    var outgoing = gateTangent(from, to, point);

    // 先试较长的贝塞尔控制臂。弧线绕得太远时逐次缩短，保持两端切向不变。
    for (double scale : new double[] {.39, .26, .15}) {
      double arm = length * scale;
      var begin = new Waypoint(null, from, from.plus(new Translation2d(arm, incoming)));
      var finish = new Waypoint(to.minus(new Translation2d(arm, outgoing)), to, null);
      var path =
          new PathPlannerPath(
              List.of(begin, finish),
              limits,
              null,
              new GoalEndState(0, point.pose().getRotation()));
      var positions = GridSearch.coordinates(path);

      if (positions.length >= 2
          && positions[positions.length - 1].getDistance(to) < 1e-6
          && appendIfValid(positions, outgoing)) {
        return true;
      }
    }

    return false;
  }

  boolean tryDetour(Translation2d[] candidate) {
    var point = goal.points().get(connectedGates());
    var positions = candidate.clone();
    int last = positions.length - 1;
    positions[0] = end();
    positions[last] = point.pose().getTranslation();

    if (positions[last].getDistance(positions[last - 1]) < 1e-6) {
      return false;
    }

    var outgoing = gateTangent(positions[last - 1], positions[last], point);
    var actual = positions[last].minus(positions[last - 1]).getAngle().orElseThrow();

    if (Math.abs(actual.minus(outgoing).getRadians()) > .35) {
      return false;
    }

    return appendIfValid(positions, outgoing);
  }

  // 连线含首尾两个点，计数和生成路径时跳过与上一条共用的首点。
  private boolean appendIfValid(Translation2d[] points, Rotation2d outgoing) {
    if (samples + points.length - 1 > 512) {
      return false;
    }

    var last = end();
    var previous = incomingTangent();

    for (int i = 1; i < points.length; i++) {
      var delta = points[i].minus(last);

      if (delta.getNorm() < 1e-6 || !goal.canTraverse(map, last, points[i])) {
        return false;
      }

      var direction = delta.getAngle().orElseThrow();

      if (previous != null && Math.abs(direction.minus(previous).getRadians()) > Math.PI / 4) {
        return false;
      }

      previous = direction;
      last = points[i];
    }

    int index = connectedGates();
    samples += points.length - 1;
    legs.add(new Leg(index, points, outgoing, goal.intervalLimits(index, limits)));
    return true;
  }

  List<PathPoint> newPoints(Pose2d measured) {
    if (samples < 3) {
      throw new IllegalArgumentException("join");
    }

    var points = new ArrayList<PathPoint>(samples);
    var origin = measured.getTranslation();
    points.add(new PathPoint(origin));

    for (var leg : legs) {
      for (int i = 1; i < leg.positions().length; i++) {
        points.add(new PathPoint(leg.positions()[i], null, leg.limits()));
      }

      var point = goal.points().get(leg.index());

      if (point.face()) {
        points.getLast().rotationTarget =
            new RotationTarget(leg.index(), point.pose().getRotation());
      }
    }

    // 等路期间车可能滑动。只复核被实测起点改变的首边和第一个转角。
    if (!origin.equals(start)) {
      var first = points.get(1).position;
      var incoming = first.minus(origin);
      var outgoing = points.get(2).position.minus(first);

      if (incoming.getNorm() < 1e-6 || !goal.canTraverse(map, origin, first)) {
        throw new IllegalArgumentException("start moved");
      }

      var turn = incoming.getAngle().orElseThrow().minus(outgoing.getAngle().orElseThrow());

      if (Math.abs(turn.getRadians()) > Math.PI / 4) {
        throw new IllegalArgumentException("start turn");
      }
    }

    return points;
  }

  // 累计本段的点数得到时间轨迹下标，门号仍然是原任务的全程编号。
  List<Gate> buildGates(PathPlannerTrajectory path) {
    var gates = new ArrayList<Gate>();
    int anchor = 0;

    for (var leg : legs) {
      anchor += leg.positions().length - 1;
      var state = path.getStates().get(anchor);
      var target = goal.points().get(leg.index());
      int number = leg.index() + 1;

      if (target.face()
          && Math.abs(state.pose.getRotation().minus(target.pose().getRotation()).getRadians())
              > SETTLE_ANGLE_RADIANS) {
        throw new IllegalArgumentException("heading " + number);
      }

      var kind = Kind.SETTLE;

      if (!target.stop()) {
        if (state.linearVelocity <= .1) {
          throw new IllegalArgumentException("stopped at pass " + number);
        }

        kind = Kind.PASS;

        if (target.face()) {
          kind = Kind.PASS_WITH_HEADING;
        }
      }

      gates.add(
          new Gate(
              number,
              state.timeSeconds,
              target.pose(),
              kind,
              leg.limits(),
              Optional.of(leg.outgoing())));
    }

    return gates;
  }
}
