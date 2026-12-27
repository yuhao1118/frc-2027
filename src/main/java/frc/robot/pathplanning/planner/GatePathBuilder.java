// 每次接一门。完整检查一条连接后才追加，失败候选不会改变已接的路径。
// 按停车门分组，预检每段时才生成 PathPlanner 可以修改的原生点。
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
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

final class GatePathBuilder {
  private record Leg(
      int index, List<Translation2d> positions, Rotation2d outgoing, PathConstraints limits) {}

  private final NavigationGrid map;
  private final PathConstraints limits;
  private final RouteGoal goal;
  private final int firstGate;
  private final Translation2d start;
  private final List<Leg> legs = new ArrayList<>();

  GatePathBuilder(
      NavigationGrid map, PathConstraints limits, RouteGoal goal, int passed, Translation2d start) {
    this.map = map;
    this.limits = limits;
    this.goal = goal;
    firstGate = passed;
    this.start = start;
  }

  RouteGoal goal() {
    return goal;
  }

  boolean startStillValid(Pose2d pose) {
    return start.getDistance(pose.getTranslation()) <= MAX_START_DRIFT_METERS
        && canTraverse(start, pose.getTranslation());
  }

  boolean canTraverse(Translation2d a, Translation2d b) {
    return goal.canTraverse(map, a, b);
  }

  private int nextIndex() {
    return firstGate + legs.size();
  }

  int nextInterval() {
    return nextIndex() + 1;
  }

  boolean complete() {
    return nextIndex() == goal.points().size();
  }

  Pose2d nextGoal() {
    return goal.points().get(nextIndex()).pose();
  }

  Translation2d end() {
    if (legs.isEmpty()) {
      return start;
    }

    return legs.getLast().positions().getLast();
  }

  private Rotation2d incomingTangent() {
    if (legs.isEmpty() || goal.points().get(legs.getLast().index()).stop()) {
      return null;
    }

    return legs.getLast().outgoing();
  }

  private Rotation2d gateTangent(Translation2d from, Translation2d to, Point point) {
    if (!goal.tangents().isEmpty()) {
      return goal.tangents().get(nextIndex());
    }
    if (point.stop()) {
      return to.minus(from).getAngle().orElseThrow();
    }

    var after = goal.points().get(nextIndex() + 1).pose().getTranslation();
    return after.minus(from).getAngle().orElseThrow();
  }

  // 普通门两侧共用切向。路径切向独立于轮组平移时车头的朝向。
  boolean tryDirect() {
    var from = end();
    var point = goal.points().get(nextIndex());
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
    var point = goal.points().get(nextIndex());
    var positions = candidate.clone();
    positions[0] = end();
    positions[positions.length - 1] = point.pose().getTranslation();
    var outgoing =
        gateTangent(positions[positions.length - 2], positions[positions.length - 1], point);

    if (!point.stop() || !goal.tangents().isEmpty()) {
      var actual =
          positions[positions.length - 1]
              .minus(positions[positions.length - 2])
              .getAngle()
              .orElseThrow();

      if (Math.abs(actual.minus(outgoing).getRadians()) > .35) {
        return false;
      }
    }

    return appendIfValid(positions, outgoing);
  }

  // 点表含首个起点，各条连接只存新增的点。
  private int sampleCount() {
    int count = 1;

    for (var leg : legs) {
      count += leg.positions().size();
    }

    return count;
  }

  private boolean appendIfValid(Translation2d[] points, Rotation2d outgoing) {
    if (sampleCount() + points.length > 512) {
      return false;
    }

    var last = end();
    var previous = incomingTangent();

    for (int i = 1; i < points.length; i++) {
      var delta = points[i].minus(last);

      if (delta.getNorm() < 1e-6 || !canTraverse(last, points[i])) {
        return false;
      }

      var direction = delta.getAngle().orElseThrow();

      if (previous != null && Math.abs(direction.minus(previous).getRadians()) > Math.PI / 4) {
        return false;
      }

      previous = direction;
      last = points[i];
    }

    int index = nextIndex();
    var added = List.copyOf(Arrays.asList(points).subList(1, points.length));

    legs.add(new Leg(index, added, outgoing, goal.intervalLimits(index, limits)));
    return true;
  }

  List<Section> sections() {
    var result = new ArrayList<Section>();
    int first = 0;

    for (int i = 0; i < legs.size(); i++) {
      if (!goal.points().get(legs.get(i).index()).stop()) {
        continue;
      }

      result.add(new Section(goal, legs.subList(first, i + 1)));
      first = i + 1;
    }

    return result;
  }

  record Section(RouteGoal goal, List<Leg> legs) {
    Point finish() {
      return goal.points().get(legs.getLast().index());
    }

    int stopNumber() {
      return legs.getLast().index() + 1;
    }

    List<PathPoint> newPoints(Pose2d measured) {
      var points = new ArrayList<PathPoint>();
      points.add(new PathPoint(measured.getTranslation()));

      for (var leg : legs) {
        for (var position : leg.positions()) {
          points.add(new PathPoint(position, null, leg.limits()));
        }

        var point = goal.points().get(leg.index());

        if (point.face()) {
          points.getLast().rotationTarget =
              new RotationTarget(leg.index(), point.pose().getRotation());
        }
      }

      return points;
    }

    // 累计本段的点数得到时间轨迹下标，门号仍然是原任务的全程编号。
    List<Gate> buildGates(PathPlannerTrajectory path) {
      var gates = new ArrayList<Gate>();
      int anchor = 0;

      for (var leg : legs) {
        anchor += leg.positions().size();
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

  static PathPlannerPath straightForWarmUp(Point stop, PathConstraints limits) {
    var goal = stop.pose();
    return new PathPlannerPath(
        PathPlannerPath.waypointsFromPoses(Pose2d.ZERO, goal),
        new PathConstraints(
            stop.maxSpeed(),
            stop.maxAccel(),
            limits.maxAngularVelocityRadPerSec(),
            limits.maxAngularAccelerationRadPerSecSq()),
        null,
        new GoalEndState(0, goal.getRotation()));
  }
}
