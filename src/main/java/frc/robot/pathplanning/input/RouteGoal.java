// 描述一个单点或一条必须按顺序通过的门序。目标不保存起点或运行进度。
// 任务的附加通行条件只能进一步缩小地图许可的范围。
package frc.robot.pathplanning.input;

import com.pathplanner.lib.path.PathConstraints;
import java.util.List;
import java.util.Optional;
import java.util.function.BiPredicate;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public record RouteGoal(
    String name,
    Optional<Pose2d> singleTarget,
    String layout,
    List<Point> points,
    List<Rotation2d> tangents,
    List<Translation2d> excludedCells,
    BiPredicate<Translation2d, Translation2d> allowsSegment) {
  private static final double NEARBY_METERS = .40;
  private static final BiPredicate<Translation2d, Translation2d> NO_EXCLUSIONS = (a, b) -> true;

  // face 为真时，过门要对准 pose 的车头角。可选的 tangents 约束行进方向，车可以横着过门。
  public record Point(
      Pose2d pose, boolean face, boolean stop, double maxSpeed, double maxAccel, int extraTurns) {
    public Point(Pose2d pose, boolean face, boolean stop, double maxSpeed, double maxAccel) {
      this(pose, face, stop, maxSpeed, maxAccel, 0);
    }
  }

  public RouteGoal {
    points = List.copyOf(points);
    tangents = List.copyOf(tangents);
    excludedCells = List.copyOf(excludedCells);
  }

  public static RouteGoal toPose(String name, Pose2d target) {
    return new RouteGoal(
        name, Optional.of(target), "", List.of(), List.of(), List.of(), NO_EXCLUSIONS);
  }

  public static RouteGoal through(String name, String layout, List<Point> points) {
    return through(name, layout, points, List.of(), List.of(), NO_EXCLUSIONS);
  }

  public static RouteGoal through(
      String name,
      String layout,
      List<Point> points,
      List<Rotation2d> tangents,
      List<Translation2d> excludedCells,
      BiPredicate<Translation2d, Translation2d> allowsSegment) {
    return new RouteGoal(
        name, Optional.empty(), layout, points, tangents, excludedCells, allowsSegment);
  }

  // 编辑文件读坏时保留带门身份，启动检查会拒绝空门序。
  public boolean requiresWaypoints() {
    return singleTarget.isEmpty();
  }

  public Pose2d target() {
    if (singleTarget.isPresent()) {
      return singleTarget.get();
    }
    if (points.isEmpty()) {
      return Pose2d.ZERO;
    }

    return points.getLast().pose();
  }

  public int lastGateNumber() {
    if (requiresWaypoints()) {
      return points.size();
    }

    return 1;
  }

  public boolean nearby(Pose2d start) {
    return !requiresWaypoints()
        && start.getTranslation().getDistance(target().getTranslation()) <= NEARBY_METERS;
  }

  public boolean canTraverse(NavigationGrid map, Translation2d a, Translation2d b) {
    return map.isSegmentFree(a, b) && allowsSegment.test(a, b);
  }

  // 相邻两端的要求都约束本区间，传进来的是全程下标，包括停车后的第一段。
  public PathConstraints intervalLimits(int index, PathConstraints drive) {
    var end = points.get(index);
    var start = points.get(Math.max(0, index - 1));
    double speed = Math.min(start.maxSpeed(), end.maxSpeed());
    double acceleration = Math.min(start.maxAccel(), end.maxAccel());

    return new PathConstraints(
        Math.min(drive.maxVelocityMPS(), speed),
        Math.min(drive.maxAccelerationMPSSq(), acceleration),
        drive.maxAngularVelocityRadPerSec(),
        drive.maxAngularAccelerationRadPerSecSq());
  }

  public boolean validFor(NavigationGrid map) {
    if (!requiresWaypoints()) {
      return Double.isFinite(target().getRotation().getRadians())
          && map.isCellFree(target().getTranslation());
    }
    if (points.isEmpty() || points.size() > 32 || !points.getLast().stop()) {
      return false;
    }
    if (!map.matches(layout)) {
      return false;
    }
    if (!tangents.isEmpty() && tangents.size() != points.size()) {
      return false;
    }

    for (var direction : tangents) {
      if (!Double.isFinite(direction.getRadians())) {
        return false;
      }
    }

    for (var point : points) {
      var position = point.pose().getTranslation();

      if (!canTraverse(map, position, position)
          || !Double.isFinite(point.pose().getRotation().getRadians())
          || !(point.maxSpeed() > 0)
          || !(point.maxAccel() > 0)
          || !Double.isFinite(point.maxSpeed())
          || !Double.isFinite(point.maxAccel())
          || (point.stop() && !point.face())) {
        return false;
      }
    }

    return true;
  }
}
