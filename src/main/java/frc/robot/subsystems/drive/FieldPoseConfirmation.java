// 只判断场地基准能否用于精确驾驶。每次曝光综合同组相机，只累计一次。
// 禁用时可用可信多标签初始化。行驶中只确认位置，不重置估计器。
package frc.robot.subsystems.drive;

import static frc.robot.lib.vision.AprilTagSolution.HeadingSource.MULTI_TAG;
import static frc.robot.lib.vision.AprilTagSolution.HeadingSource.QUALIFIED_SINGLE_TAG;

import frc.robot.subsystems.vision.VisionObservation;
import java.util.Comparator;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;

final class FieldPoseConfirmation {
  private enum Status {
    UNCONFIRMED,
    CONFIRMED,
    AWAITING_RECHECK
  }

  record Decision(VisionObservation confirmedBy, String reason, boolean initialize) {
    static final Decision FUSE_ONLY = new Decision(null, "Accepted", false);
  }

  private static final Comparator<VisionObservation> PRIORITY =
      Comparator.comparing((VisionObservation v) -> v.headingSource() != MULTI_TAG)
          .thenComparingDouble(VisionObservation::xyStdDev)
          .thenComparing(VisionObservation::source);

  private final Streak multi = new Streak(5, .30);
  private final Streak single = new Streak(15, .80);
  private Status status = Status.UNCONFIRMED;
  private double latest = Double.NEGATIVE_INFINITY;

  boolean isConfirmed() {
    return status == Status.CONFIRMED;
  }

  void confirm() {
    status = Status.CONFIRMED;
    clearEvidence();
  }

  // 短缺样可能持续多个周期。只给已有基准留一次快速复核的机会。
  void interrupt(boolean canRecheck) {
    clearEvidence();

    if (!canRecheck) {
      status = Status.UNCONFIRMED;
    } else if (isConfirmed()) {
      status = Status.AWAITING_RECHECK;
    }
  }

  Decision observe(List<VisionObservation> exposure, Pose2d historical, boolean disabled) {
    if (isConfirmed()) {
      return Decision.FUSE_ONLY;
    }

    var best =
        exposure.stream()
            .filter(
                v -> v.headingSource() == MULTI_TAG || v.headingSource() == QUALIFIED_SINGLE_TAG)
            .min(PRIORITY)
            .orElse(null);

    if (best == null) {
      return Decision.FUSE_ONLY;
    }

    // 冷启动时历史可能还在原点，先用最可靠的多标签解与其余相机互证。
    boolean multiTag = best.headingSource() == MULTI_TAG;
    boolean initialize = disabled && multiTag;
    var expected = historical;

    if (initialize) {
      expected = best.pose();
    }

    double time = best.timestampSeconds();

    if (!agrees(exposure, expected)) {
      if (time >= latest) {
        clearEvidence();
        latest = time;
      }

      return Decision.FUSE_ONLY;
    }

    if (initialize) {
      return new Decision(best, "InitialMultiTagSeed", true);
    }
    if (multiTag && status == Status.AWAITING_RECHECK) {
      confirm();
      return new Decision(best, "MultiTagReconfirmed", false);
    }

    // 迟到帧仍可融合，但不能靠多台相机在同一时刻凑足连续帧数。
    if (time <= latest) {
      return Decision.FUSE_ONLY;
    }

    latest = time;

    if (multiTag && multi.add(time)) {
      confirm();
      return new Decision(best, "MultiTagConverged", false);
    }
    if (!multiTag && single.add(time)) {
      confirm();
      return new Decision(best, "SingleTagConverged", false);
    }

    return Decision.FUSE_ONLY;
  }

  private static boolean agrees(List<VisionObservation> exposure, Pose2d expected) {
    for (var observation : exposure) {
      boolean matches =
          switch (observation.headingSource()) {
            case MULTI_TAG -> within(expected, observation.pose(), .10, 5);
            case QUALIFIED_SINGLE_TAG -> within(expected, observation.pose(), .05, 3);
            default -> true;
          };

      if (!matches) {
        return false;
      }
    }

    return true;
  }

  private static boolean within(Pose2d expected, Pose2d measured, double meters, double degrees) {
    double distance = measured.getTranslation().getDistance(expected.getTranslation());
    double angle = measured.getRotation().minus(expected.getRotation()).getRadians();

    // 恰好在上限时，允许单位换算或坐标相减产生的舍入误差。
    return distance <= meters + 1e-12 && Math.abs(angle) <= Math.toRadians(degrees) + 1e-12;
  }

  private void clearEvidence() {
    multi.count = 0;
    single.count = 0;
    latest = Double.NEGATIVE_INFINITY;
  }

  private static final class Streak {
    final int frames;
    final double seconds;
    int count;
    double first;
    double last;

    Streak(int frames, double seconds) {
      this.frames = frames;
      this.seconds = seconds;
    }

    boolean add(double time) {
      if (count == 0 || time > Math.nextUp(last + .12)) {
        count = 0;
        first = time;
      }

      last = time;
      count++;
      return count >= frames && time >= Math.nextDown(first + seconds);
    }
  }
}
