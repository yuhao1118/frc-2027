// 只核实测和参考能否经过，记录上次通过检查的位置。
// 起步检查静止和起点，运动时检查实测、参考和两者之间的连线。
package frc.robot.pathplanning.execution;

import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Step;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.planner.TrajectorySegment.Kind;
import java.util.List;
import java.util.function.BiPredicate;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class MotionChecks {
  private static final double MAX_TRACKING_ERROR_METERS = .25;

  private final BiPredicate<Translation2d, Translation2d> extraClearance;
  private final NavigationGrid map;
  private Translation2d previous;
  private Translation2d previousTarget;

  public MotionChecks(
      NavigationGrid map, BiPredicate<Translation2d, Translation2d> extraClearance) {
    this.map = map;
    this.extraClearance = extraClearance;
  }

  public boolean canTraverse(Translation2d from, Translation2d to) {
    return map.isSegmentFree(from, to) && (extraClearance == null || extraClearance.test(from, to));
  }

  // 构造命令时核一次整条门序，不能先走完第一段才发现下一门被占用。
  public boolean validWaypoints(List<Point> points) {
    return !points.isEmpty()
        && points.getLast().stop()
        && points.stream()
            .map(point -> point.pose().getTranslation())
            .allMatch(p -> canTraverse(p, p));
  }

  public boolean startClear(Pose2d pose, ChassisVelocities speed) {
    var start = pose.getTranslation();

    return Math.hypot(speed.vx, speed.vy) <= TrajectoryConfig.SETTLE_SPEED_METERS_PER_SECOND
        && Math.abs(speed.omega) <= TrajectoryConfig.SETTLE_OMEGA_RADIANS_PER_SECOND
        && canTraverse(start, start);
  }

  public void reset(Pose2d pose) {
    previous = pose.getTranslation();
    previousTarget = previous;
  }

  public boolean advanceMotion(Pose2d pose) {
    var current = pose.getTranslation();

    if (!canTraverse(previous, current)) {
      return false;
    }

    previous = current;
    return true;
  }

  public boolean advanceReference(Pose2d pose, ChassisVelocities measured, Step step) {
    var sample = step.reference().pose;

    if (!isFinite(sample, step.fieldRelativeVelocity())
        || step.errorMeters() > MAX_TRACKING_ERROR_METERS) {
      return false;
    }

    // 八字路线可能从反向经过同一门。通过门必须实测向前，停车门已经按低速持稳。
    var gate = step.passedGate();

    if (gate != null
        && gate.kind() != Kind.SETTLE
        && !gate.crossingForward(measured.toFieldRelative(pose.getRotation()))) {
      return false;
    }

    var target = sample.getTranslation();

    // 实测位置到参考点的连线可能切弯穿障。即使这条线安全，前后两个参考点之间也可能跨过障碍。
    if (!canTraverse(pose.getTranslation(), target) || !canTraverse(previousTarget, target)) {
      return false;
    }

    previousTarget = target;
    return true;
  }

  public boolean isFinite(Pose2d pose, ChassisVelocities speed) {
    return Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians())
        && Double.isFinite(Math.hypot(speed.vx, speed.vy))
        && Double.isFinite(speed.omega);
  }
}
