// 只核实测和参考能否经过，记录上次通过检查的位置。
// 调用方负责取当拍数据、选择失败原因和停车。
package frc.robot.pathplanning.execution;

import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Step;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.planner.TrajectorySegment;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class MotionChecks {
  private static final double MAX_TRACKING_ERROR_METERS = .25;

  private final RouteGoal goal;
  private final NavigationGrid map;
  private final double budgetSeconds;
  private Translation2d previous;
  private Translation2d previousTarget;

  public MotionChecks(RouteGoal goal, NavigationGrid map, double budgetSeconds) {
    this.goal = goal;
    this.map = map;
    this.budgetSeconds = budgetSeconds;
  }

  public boolean startClear(Pose2d current) {
    var start = current.getTranslation();
    return goal.canTraverse(map, start, start);
  }

  public boolean shortSegmentClear(Pose2d current) {
    if (!goal.nearby(current)) {
      return true;
    }

    return goal.canTraverse(map, current.getTranslation(), goal.target().getTranslation());
  }

  public void resetForRun(Pose2d pose) {
    previous = pose.getTranslation();
    resetReference(pose);
  }

  public void resetReference(Pose2d pose) {
    previousTarget = pose.getTranslation();
  }

  public boolean advanceMotion(Pose2d pose) {
    var current = pose.getTranslation();

    if (!goal.canTraverse(map, previous, current)) {
      return false;
    }

    previous = current;
    return true;
  }

  public boolean advanceReference(Pose2d pose, Step step) {
    var target = step.reference().pose().getTranslation();

    // 实测位置到参考点的连线可能切弯穿障。即使这条线安全，前后两个参考点之间也可能跨过障碍。
    if (!goal.canTraverse(map, pose.getTranslation(), target)) {
      return false;
    }
    if (!goal.canTraverse(map, previousTarget, target)) {
      return false;
    }

    previousTarget = target;
    return true;
  }

  public boolean offTrack(Step step) {
    return step.errorMeters() > MAX_TRACKING_ERROR_METERS;
  }

  public boolean fitsBudget(TrajectorySegment next, double elapsed) {
    return !goal.requiresWaypoints() || elapsed + next.duration() <= budgetSeconds;
  }

  public boolean atStop(int number, Pose2d pose, ChassisVelocities speed) {
    var stop = goal.points().get(number - 1).pose();
    double distance = stop.getTranslation().getDistance(pose.getTranslation());
    double angle = Math.abs(stop.getRotation().minus(pose.getRotation()).getRadians());

    return distance <= TrajectoryConfig.SETTLE_POSITION_METERS
        && angle <= TrajectoryConfig.SETTLE_ANGLE_RADIANS
        && isStationary(speed);
  }

  public boolean isStationary(ChassisVelocities speed) {
    return Math.hypot(speed.vx, speed.vy) <= TrajectoryConfig.SETTLE_SPEED_METERS_PER_SECOND
        && Math.abs(speed.omega) <= TrajectoryConfig.SETTLE_OMEGA_RADIANS_PER_SECOND;
  }

  public boolean isFinite(Step step) {
    return isFinite(step.reference().pose(), step.fieldRelativeVelocity());
  }

  public boolean isFinite(Pose2d pose, ChassisVelocities speed) {
    return Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians())
        && Double.isFinite(speed.vx)
        && Double.isFinite(speed.vy)
        && Double.isFinite(speed.omega);
  }
}
