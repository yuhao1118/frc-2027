// 检查起步、等路和跟随时的运动边界，保留上一拍的实测点与参考点。
// 先核本拍位置，再核参考和实际过门方向。失败时记录理由，由命令退出停车。
package frc.robot.pathplanning.execution;

import static frc.robot.pathplanning.execution.ExecutionLog.recordExit;

import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Status;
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
  private static final double PLAN_WAIT_SECONDS = 1;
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

  public boolean canStart(Pose2d pose, ChassisVelocities speed, Pose2d goal) {
    var target = goal.getTranslation();
    return map.ready()
        && Double.isFinite(goal.getRotation().getRadians())
        && canTraverse(target, target)
        && startClear(pose, speed);
  }

  public boolean canStart(Pose2d pose, ChassisVelocities speed, List<Point> waypoints) {
    if (!map.ready() || waypoints.isEmpty()) {
      return false;
    }

    // 搜索前查完整条门序，包括终点。
    for (var point : waypoints) {
      var target = point.pose().getTranslation();
      if (!canTraverse(target, target)) {
        return false;
      }
    }

    return startClear(pose, speed);
  }

  private boolean startClear(Pose2d pose, ChassisVelocities speed) {
    var start = pose.getTranslation();

    boolean stopped =
        Math.hypot(speed.vx, speed.vy) <= TrajectoryConfig.SETTLE_SPEED_METERS_PER_SECOND
            && Math.abs(speed.omega) <= TrajectoryConfig.SETTLE_OMEGA_RADIANS_PER_SECOND;
    return stopped && isFinite(pose, speed) && canTraverse(start, start);
  }

  public double beginPlanning(Pose2d pose, double now) {
    previous = pose.getTranslation();
    previousTarget = previous;
    return now + PLAN_WAIT_SECONDS;
  }

  public boolean advanceMotion(
      boolean available, Pose2d pose, ChassisVelocities speed, double now, double deadline) {
    var current = pose.getTranslation();

    if (!available || !isFinite(pose, speed) || !canTraverse(previous, current)) {
      recordExit("FAULT");
      return false;
    }
    if (now >= deadline) {
      recordExit("TIMEOUT");
      return false;
    }

    previous = current;
    return true;
  }

  public boolean advanceReference(Pose2d pose, ChassisVelocities measured, Step step) {
    if (step.status() == Status.TIMEOUT) {
      recordExit("TIMEOUT");
      return false;
    }

    var sample = step.reference().pose;

    if (!isFinite(sample, step.fieldRelativeVelocity())
        || step.errorMeters() > MAX_TRACKING_ERROR_METERS) {
      recordExit("FAULT");
      return false;
    }

    // 八字路线可能从反向经过同一门。通过门必须实测向前，停车门已经按低速持稳。
    var gate = step.passedGate();

    if (gate != null && gate.kind() != Kind.SETTLE) {
      var fieldVelocity = measured.toFieldRelative(pose.getRotation());

      if (!gate.crossingForward(fieldVelocity)) {
        recordExit("FAULT");
        return false;
      }
    }

    var target = sample.getTranslation();

    // 实测位置到参考点的连线可能切弯穿障。即使这条线安全，前后两个参考点之间也可能跨过障碍。
    if (!canTraverse(pose.getTranslation(), target) || !canTraverse(previousTarget, target)) {
      recordExit("FAULT");
      return false;
    }

    previousTarget = target;
    return true;
  }

  /** 每轮对位只限制首次持稳的时间。持稳后仍实时判断是否偏离。 */
  public static final class Alignment {
    private static final double TIMEOUT_SECONDS = 5;
    private static final double STABLE_SECONDS = .15;
    private double deadline;
    private double stableSince = Double.NaN;

    public Alignment(double start) {
      deadline = start + TIMEOUT_SECONDS;
    }

    public boolean update(double now, boolean within) {
      stableSince = MotionChecks.stableSince(within, stableSince, now);

      if (now - stableSince >= STABLE_SECONDS) {
        deadline = Double.POSITIVE_INFINITY;
        return true;
      }

      return false;
    }

    public boolean timedOut(double now) {
      return now >= deadline;
    }
  }

  // 直接对位用平面距离与速率，沿线驾驶只比较横向分量。
  public static boolean withinTolerance(double distance, double angle, double speed, double omega) {
    return distance <= .05
        && Math.abs(angle) <= Math.toRadians(2)
        && speed <= .10
        && Math.abs(omega) <= .15;
  }

  public static double stableSince(boolean within, double since, double now) {
    if (!within) {
      return Double.NaN;
    }
    if (Double.isNaN(since)) {
      return now;
    }

    return since;
  }

  private static boolean isFinite(Pose2d pose, ChassisVelocities speed) {
    return Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians())
        && Double.isFinite(Math.hypot(speed.vx, speed.vy))
        && Double.isFinite(speed.omega);
  }
}
