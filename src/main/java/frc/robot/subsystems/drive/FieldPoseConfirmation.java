// 判断机器人的位置和朝向是否已经在场地上得到确认。
// 每次曝光先核对所有独立证据，再决定初始化、短时缺样后的复核或持续确认。
package frc.robot.subsystems.drive;

import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.subsystems.vision.VisionObservation;
import java.util.Comparator;
import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;

final class FieldPoseConfirmation {
  private enum Status {
    UNCONFIRMED,
    CONFIRMED,
    AWAITING_RECHECK
  }

  /** 只在禁用初始化时重置位姿。其他结果均由估计器继续逐相机融合。 */
  record Decision(VisionObservation confirmedBy, String reason, boolean initialize) {
    static final Decision FUSE_ONLY = new Decision(null, "Accepted", false);
  }

  // 快速复核与从零开始累计是两种判断，分别保留实车标定入口。
  private static final Tolerance RECHECK = new Tolerance(.10, Math.toRadians(5));
  private static final Tolerance MULTI_TAG = new Tolerance(.10, Math.toRadians(5));
  private static final Tolerance SINGLE_TAG = new Tolerance(.05, Math.toRadians(3));
  private static final Comparator<VisionObservation> BY_UNCERTAINTY =
      Comparator.comparingDouble(VisionObservation::xyStdDev)
          .thenComparing(VisionObservation::source);

  private final VisionConvergence convergence = new VisionConvergence();
  private Status status = Status.UNCONFIRMED;

  boolean isConfirmed() {
    return status == Status.CONFIRMED;
  }

  /** 重置到已知位置后，从这次定位重新开始。 */
  void confirm() {
    status = Status.CONFIRMED;
    convergence.clear();
  }

  /** 短缺样期间可能连续几个周期没有数据，保留已确认过的资格直到故障加重。 */
  void interrupt(boolean canRecheck) {
    convergence.clear();

    if (!canRecheck) {
      status = Status.UNCONFIRMED;
    } else if (isConfirmed()) {
      status = Status.AWAITING_RECHECK;
    }
  }

  /** 输入为同一次新鲜曝光的全部合格观测，以及融合前该时刻的历史位姿。 */
  Decision observe(List<VisionObservation> exposure, Pose2d historical, boolean disabled) {
    if (isConfirmed()) {
      return Decision.FUSE_ONLY;
    }

    var candidate =
        bestOfType(exposure, HeadingSource.MULTI_TAG)
            .or(() -> bestOfType(exposure, HeadingSource.QUALIFIED_SINGLE_TAG));

    if (candidate.isEmpty()) {
      return Decision.FUSE_ONLY;
    }

    var best = candidate.get();
    boolean multiTag = best.headingSource() == HeadingSource.MULTI_TAG;

    if (disabled && multiTag) {
      return initialize(exposure, best);
    }
    if (multiTag && status == Status.AWAITING_RECHECK && agrees(exposure, historical, RECHECK)) {
      return confirmWith(best, "MultiTagReconfirmed");
    }

    return checkConvergence(exposure, historical, best);
  }

  private Decision initialize(List<VisionObservation> exposure, VisionObservation seed) {
    // 冷启动时历史估计可能还在原点，用最可靠的多标签位置核对同组相机。
    if (!agrees(exposure, seed.pose(), MULTI_TAG)) {
      convergence.conflict(seed.timestampSeconds());
      return Decision.FUSE_ONLY;
    }

    return new Decision(seed, "InitialMultiTagSeed", true);
  }

  private Decision checkConvergence(
      List<VisionObservation> exposure, Pose2d historical, VisionObservation best) {
    if (!agrees(exposure, historical, MULTI_TAG)) {
      convergence.conflict(best.timestampSeconds());
      return Decision.FUSE_ONLY;
    }

    if (!convergence.observe(best.timestampSeconds(), best.headingSource())) {
      return Decision.FUSE_ONLY;
    }
    if (best.headingSource() == HeadingSource.MULTI_TAG) {
      return confirmWith(best, "MultiTagConverged");
    }

    return confirmWith(best, "SingleTagConverged");
  }

  private Decision confirmWith(VisionObservation observation, String reason) {
    confirm();
    return new Decision(observation, reason, false);
  }

  private static Optional<VisionObservation> bestOfType(
      List<VisionObservation> exposure, HeadingSource source) {
    return exposure.stream()
        .filter(observation -> observation.headingSource() == source)
        .min(BY_UNCERTAINTY);
  }

  /** 只有可以参与确认的独立观测才有否决权，且必须各自符合对应阈值。 */
  private static boolean agrees(
      List<VisionObservation> exposure, Pose2d expected, Tolerance multiTagTolerance) {
    for (var observation : exposure) {
      boolean matches =
          switch (observation.headingSource()) {
            case MULTI_TAG -> multiTagTolerance.matches(expected, observation.pose());
            case QUALIFIED_SINGLE_TAG -> SINGLE_TAG.matches(expected, observation.pose());
            case NONE, ASSISTED, SINGLE_TAG -> true;
          };

      if (!matches) {
        return false;
      }
    }

    return true;
  }

  private record Tolerance(double meters, double radians) {
    // 恰好落在上限时，角度换算或坐标相减可能引入末位舍入误差。
    private static final double ROUNDING_TOLERANCE = 1e-12;

    boolean matches(Pose2d expected, Pose2d measured) {
      double distance = measured.getTranslation().getDistance(expected.getTranslation());
      double angle = measured.getRotation().minus(expected.getRotation()).getRadians();
      return distance <= meters + ROUNDING_TOLERANCE
          && Math.abs(angle) <= radians + ROUNDING_TOLERANCE;
    }
  }
}
