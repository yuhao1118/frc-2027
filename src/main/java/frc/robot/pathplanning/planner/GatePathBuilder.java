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
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.input.TrajectoryConfig;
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

  private final BiPredicate<Translation2d, Translation2d> canTraverse;
  private final PathConstraints limits;
  private final double smoothingDistance;
  private final List<Point> waypoints;
  private final int passedBeforeSegment;
  private final List<PathPoint> points = new ArrayList<>();
  private final List<Leg> legs = new ArrayList<>();

  GatePathBuilder(
      List<Point> waypoints,
      int passed,
      Translation2d start,
      TrajectoryConfig model,
      BiPredicate<Translation2d, Translation2d> canTraverse) {
    this.waypoints = waypoints;
    limits = model.limits();
    smoothingDistance = model.smoothingDistance();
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

  boolean endsAtStop() {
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

  // AD* 给出绕行点列，不保证进出门的切向。保留绕障的转折，在两端按门向接入。
  boolean append(Translation2d[] candidate) {
    int last = candidate.length - 1;
    var from = candidate[0];
    var to = candidate[last];
    var point = waypoints.get(connectedGates());
    var incoming = candidate[1].minus(from).getAngle().orElseThrow();

    if (!legs.isEmpty()) {
      incoming = legs.getLast().outgoing();
    }

    var outgoing = gateTangent(candidate[last - 1], to, point);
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
    var waypoints = PathPlannerPath.waypointsFromPoses(anchors);
    var endState = new GoalEndState(0, point.pose().getRotation());
    var curve = new PathPlannerPath(waypoints, limits, null, endState);
    var positions = GridSearch.coordinates(curve);

    if (positions.length < 2 || !positions[positions.length - 1].equals(to)) {
      return false;
    }

    return appendIfValid(positions, outgoing);
  }

  // 先完整检查，再一次写入原生点列。失败候选不留下任何部分路径。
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

    if (Math.abs(previous.minus(outgoing).getRadians()) > .35) {
      return false;
    }

    int index = connectedGates();
    var gate = waypoints.get(index);
    var prior = waypoints.get(Math.max(0, index - 1));
    // 区间两端同时限速。即使从中途停车门重新出发，上一门的约束也生效。
    double speed = Math.min(prior.maxSpeed(), gate.maxSpeed());
    double acceleration = Math.min(prior.maxAccel(), gate.maxAccel());
    var approach =
        new PathConstraints(
            Math.min(limits.maxVelocityMPS(), speed),
            Math.min(limits.maxAccelerationMPSSq(), acceleration),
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
