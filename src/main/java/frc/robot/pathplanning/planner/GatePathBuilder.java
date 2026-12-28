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
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.planner.TrajectorySegment.Gate;
import frc.robot.pathplanning.planner.TrajectorySegment.Kind;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BiPredicate;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

final class GatePathBuilder {
  private record Leg(int anchor, Rotation2d outgoing, PathConstraints limits) {}

  final BiPredicate<Translation2d, Translation2d> canTraverse;
  private final PathConstraints limits;
  private final List<Point> waypoints;
  private final int passedBeforeSegment;
  private final List<PathPoint> points = new ArrayList<>();
  private final List<Leg> legs = new ArrayList<>();

  GatePathBuilder(
      List<Point> waypoints,
      int passed,
      Translation2d start,
      PathConstraints limits,
      BiPredicate<Translation2d, Translation2d> canTraverse) {
    this.waypoints = waypoints;
    this.limits = limits;
    this.canTraverse = canTraverse;
    passedBeforeSegment = passed;
    points.add(new PathPoint(start));
  }

  boolean startStillValid(Pose2d pose) {
    return points.getFirst().position.getDistance(pose.getTranslation()) <= MAX_START_DRIFT_METERS;
  }

  // 已接好的门数正好是下一门的数组下标，跨停车段仍沿用全程编号。
  private int connectedGates() {
    return passedBeforeSegment + legs.size();
  }

  boolean complete() {
    return !legs.isEmpty() && finish().stop();
  }

  Point finish() {
    return waypoints.get(connectedGates() - 1);
  }

  Pose2d nextGoal() {
    return waypoints.get(connectedGates()).pose();
  }

  Translation2d end() {
    return points.getLast().position;
  }

  private Rotation2d gateTangent(Translation2d from, Translation2d to, Point point) {
    if (point.tangent() != null) {
      return point.tangent();
    }
    if (point.stop()) {
      return to.minus(from).getAngle().orElseThrow();
    }

    var after = waypoints.get(connectedGates() + 1).pose().getTranslation();
    return after.minus(from).getAngle().orElseThrow();
  }

  // 普通门两侧共用切向。路径切向独立于轮组平移时车头的朝向。
  boolean tryDirect() {
    var from = end();
    var point = waypoints.get(connectedGates());
    var to = point.pose().getTranslation();
    double length = from.getDistance(to);

    if (length < .04) {
      return false;
    }

    var incoming = to.minus(from).getAngle().orElseThrow();

    if (!legs.isEmpty()) {
      incoming = legs.getLast().outgoing();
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

  boolean tryDetour(Translation2d[] positions) {
    var point = waypoints.get(connectedGates());
    int last = positions.length - 1;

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

  // 先完整检查，再把当前门一次写入原生点列。失败候选不留下任何部分路径。
  private boolean appendIfValid(Translation2d[] positions, Rotation2d outgoing) {
    Rotation2d previous = null;

    if (!legs.isEmpty()) {
      previous = legs.getLast().outgoing();
    }

    for (int i = 1; i < positions.length; i++) {
      var from = positions[i - 1];
      var to = positions[i];
      var delta = to.minus(from);

      if (delta.getNorm() < 1e-6 || !canTraverse.test(from, to)) {
        return false;
      }

      var direction = delta.getAngle().orElseThrow();

      if (previous != null && Math.abs(direction.minus(previous).getRadians()) > Math.PI / 4) {
        return false;
      }

      previous = direction;
    }

    int index = connectedGates();
    var gate = waypoints.get(index);
    var prior = waypoints.get(Math.max(0, index - 1));
    // 区间两端同时限速。即使从中途停车门重新出发，上一门的约束也生效。
    var approach =
        new PathConstraints(
            Math.min(limits.maxVelocityMPS(), Math.min(prior.maxSpeed(), gate.maxSpeed())),
            Math.min(limits.maxAccelerationMPSSq(), Math.min(prior.maxAccel(), gate.maxAccel())),
            limits.maxAngularVelocityRadPerSec(),
            limits.maxAngularAccelerationRadPerSecSq());

    for (int i = 1; i < positions.length; i++) {
      points.add(new PathPoint(positions[i], null, approach));
    }

    if (gate.face()) {
      points.getLast().rotationTarget = new RotationTarget(index, gate.pose().getRotation());
    }

    legs.add(new Leg(points.size() - 1, outgoing, approach));
    return true;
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

      if (!canTraverse.test(origin, first)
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
      int index = passedBeforeSegment + gates.size();
      int number = index + 1;
      var target = waypoints.get(index);
      var state = path.getState(leg.anchor());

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
          new Gate(number, state.timeSeconds, target.pose(), kind, leg.limits(), leg.outgoing()));
    }

    return gates;
  }
}
