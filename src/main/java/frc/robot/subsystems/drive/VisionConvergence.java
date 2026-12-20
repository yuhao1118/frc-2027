// 按曝光时刻检查融合前的位姿与独立视觉是否持续一致。
// 只保存尚未确认的证据，确认和重置场地基准由 DrivePoseEstimator 负责。
package frc.robot.subsystems.drive;

import frc.robot.subsystems.vision.VisionObservation;
import frc.robot.subsystems.vision.VisionObservation.HeadingSource;
import org.wpilib.math.geometry.Pose2d;

final class VisionConvergence {
  // 刚好落在上限时，旋转角换算或坐标相减可能引入末位舍入误差。
  private static final double ROUNDING_TOLERANCE = 1e-12;
  private static final double MAX_GAP_SECONDS = .12;
  private static final Criteria MULTI_TAG = new Criteria(5, .30, .10, Math.toRadians(5));
  private static final Criteria SINGLE_TAG = new Criteria(15, .80, .05, Math.toRadians(3));

  private record Criteria(int frames, double seconds, double meters, double radians) {
    boolean matches(Pose2d historical, Pose2d measured) {
      double distance = measured.getTranslation().getDistance(historical.getTranslation());
      double angle = measured.getRotation().minus(historical.getRotation()).getRadians();
      return distance <= meters + ROUNDING_TOLERANCE
          && Math.abs(angle) <= radians + ROUNDING_TOLERANCE;
    }
  }

  private static final class Streak {
    private int count;
    private double first;
    private double last;

    boolean add(double time, Criteria criteria) {
      if (count == 0 || time > Math.nextUp(last + MAX_GAP_SECONDS)) {
        count = 0;
        first = time;
      }
      last = time;
      count++;
      return count >= criteria.frames() && time >= Math.nextDown(first + criteria.seconds());
    }
  }

  private final Streak multi = new Streak();
  private final Streak single = new Streak();
  private double latest = Double.NEGATIVE_INFINITY;

  static boolean canReconfirm(Pose2d historical, Pose2d measured) {
    return MULTI_TAG.matches(historical, measured);
  }

  /** 多相机同一曝光可以分别融合，但不能重复累计。两类证据独立计时，冲突则同时中断。 */
  boolean observe(Pose2d historical, VisionObservation observation) {
    double time = observation.timestampSeconds();
    if (time < latest) {
      return false;
    }
    Criteria criteria;
    Streak streak;
    if (observation.headingSource() == HeadingSource.MULTI_TAG) {
      criteria = MULTI_TAG;
      streak = multi;
    } else if (observation.headingSource() == HeadingSource.QUALIFIED_SINGLE_TAG) {
      criteria = SINGLE_TAG;
      streak = single;
    } else {
      return false;
    }
    if (!criteria.matches(historical, observation.pose())) {
      clear();
      latest = time;
      return false;
    }
    if (time == latest) {
      return false;
    }
    latest = time;
    return streak.add(time, criteria);
  }

  void clear() {
    multi.count = 0;
    single.count = 0;
    latest = Double.NEGATIVE_INFINITY;
  }
}
