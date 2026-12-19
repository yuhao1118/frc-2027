// 只处理普通移动段里持续低速且落后的情况。每段最多一次，不能据此判断障碍物类型。
// 输入均来自同一跟随器。暂停期间参考点保持不变，时间预算仍按真实控制时间消耗。
package frc.robot.pathplanning;

import static frc.robot.pathplanning.TrajectoryConstants.*;

import choreo.trajectory.SwerveSample;
import frc.robot.pathplanning.GatedTrajectoryFollower.Recovery;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

final class StallRecovery {
  private Translation2d candidate;
  private double candidateSince;
  private double attemptSince = Double.NaN;
  private double originalDistance;
  private boolean resumed;

  Recovery update(
      double now,
      double dt,
      Pose2d pose,
      ChassisVelocities measured,
      SwerveSample reference,
      ChassisVelocities requested,
      boolean awayFromGate) {
    if (!Double.isNaN(attemptSince) && !resumed) {
      return retry(now, pose, measured, reference);
    }

    double expected = Math.hypot(reference.vx, reference.vy);
    double speed = Math.hypot(measured.vx, measured.vy);
    boolean slow =
        awayFromGate
            && dt <= RECOVERY_MAX_SAMPLE_GAP_SECONDS
            && expected >= RECOVERY_MIN_SPEED
            && (requested.vx * reference.vx + requested.vy * reference.vy)
                >= RECOVERY_MIN_SPEED * expected
            && speed <= RECOVERY_MAX_STALLED_SPEED
            && speed <= expected * RECOVERY_SPEED_RATIO;
    var error = reference.getPose().getTranslation().minus(pose.getTranslation());
    if (!slow || error.dot(tangent(reference)) < RECOVERY_MIN_LAG_METERS) {
      candidate = null;
      if (resumed) return Recovery.RESUMED;
      return Recovery.TRACKING;
    }

    if (candidate == null
        || candidate.getDistance(pose.getTranslation()) > RECOVERY_MAX_DRIFT_METERS) {
      candidate = pose.getTranslation();
      candidateSince = now;
    }
    if (now - candidateSince < RECOVERY_CONFIRM_SECONDS) return Recovery.CHECKING;
    if (resumed) return Recovery.SECOND_STALL;

    attemptSince = now;
    originalDistance = error.getNorm();
    return retry(now, pose, measured, reference);
  }

  private Recovery retry(
      double now, Pose2d pose, ChassisVelocities measured, SwerveSample reference) {
    double elapsed = now - attemptSince;
    var target = reference.getPose();
    var error = target.getTranslation().minus(pose.getTranslation());
    var forward = tangent(reference);
    double distance = error.getNorm();
    double angle = target.getRotation().minus(pose.getRotation()).getRadians();
    if (elapsed >= RECOVERY_TIMEOUT_SECONDS) return Recovery.DEADLINE;
    if (distance > RECOVERY_MAX_DISTANCE_METERS
        || error.dot(forward) <= 0
        || Math.abs(error.cross(forward)) > RECOVERY_MAX_LATERAL_METERS
        || Math.abs(angle) > RECOVERY_MAX_HEADING_RADIANS) {
      return Recovery.OUTSIDE_CORRIDOR;
    }
    if (elapsed < RECOVERY_PAUSE_SECONDS) return Recovery.PAUSED;

    // 接近冻结点还要有同向实测速度，单次位姿修正不能让轨迹继续。
    var velocity = measured.toFieldRelative(pose.getRotation());
    double along = new Translation2d(velocity.vx, velocity.vy).dot(forward);
    boolean progressed = originalDistance - distance >= RECOVERY_PROGRESS_METERS;
    if (elapsed >= RECOVERY_PAUSE_SECONDS + RECOVERY_PROGRESS_SECONDS && !progressed) {
      return Recovery.NO_PROGRESS;
    }
    if (distance <= RECOVERY_RESUME_DISTANCE_METERS
        && progressed
        && along > SETTLE_SPEED_METERS_PER_SECOND) {
      resumed = true;
      candidate = null;
      return Recovery.RESUMED;
    }
    return Recovery.RETRYING;
  }

  // 首次检查先要求足够的参考平移速度。暂停之后同一参考点仍有相同的非零切向。
  private static Translation2d tangent(SwerveSample sample) {
    var vector = new Translation2d(sample.vx, sample.vy);
    return vector.div(vector.getNorm());
  }

  ChassisVelocities retryVelocity(SwerveSample reference, Pose2d pose) {
    var error = reference.getPose().getTranslation().minus(pose.getTranslation());
    var velocity = error.times(RECOVERY_RETRY_SPEED / error.getNorm());
    return new ChassisVelocities(velocity.getX(), velocity.getY(), 0);
  }
}
