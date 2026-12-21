// r4 及更早的 109 字节日志结构。字段顺序和枚举序号固定。
// 只在旧输入边界解释历史算法与质量例外，不从当前检测快照补证据。
package frc.robot.subsystems.vision.replay;

import frc.robot.lib.vision.AprilTagFrame;
import frc.robot.lib.vision.AprilTagNoise;
import frc.robot.lib.vision.AprilTagSolution;
import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.lib.vision.AprilTagSolution.Status;

public record FrameObservation(
    int cameraIndex,
    long sequence,
    double captureTime,
    double publishTime,
    double timeSyncAge,
    double x,
    double y,
    double z,
    double roll,
    double pitch,
    double yaw,
    int tagCount,
    double distance,
    double ambiguity,
    boolean independentHeading,
    SolveStrategy solve) {

  // 旧帧未记录系数。保留当时的值，不跟随以后新镜头的标定调整。
  private static final AprilTagNoise LEGACY_NOISE = new AprilTagNoise(.05, .03, .15, .05);

  /** 枚举序号供旧日志恢复，只能向末尾追加。LOWEST_AMBIGUITY 仅用于回放。 */
  public enum SolveStrategy {
    MULTITAG,
    HEADING_ASSISTED_SINGLE_TAG,
    LOWEST_AMBIGUITY,
    SINGLE_TAG_PNP,
    NO_SOLUTION,
    CONSTRAINED,
    FREE_HEADING_SINGLE_TAG,
    QUALIFIED_SINGLE_TAG_PNP
  }

  public AprilTagFrame toFrame() {
    var solution =
        new AprilTagSolution(
            x, y, z, roll, pitch, yaw, tagCount, distance, ambiguity, status(), headingSource());
    return new AprilTagFrame(
        cameraIndex, sequence, captureTime, publishTime, timeSyncAge, solution, LEGACY_NOISE);
  }

  private Status status() {
    if (solve == SolveStrategy.NO_SOLUTION) {
      return Status.NO_SOLUTION;
    }
    if (tagCount == 0) {
      return Status.NO_TAGS;
    }
    if (tagCount == 1
        && solve != SolveStrategy.SINGLE_TAG_PNP
        && solve != SolveStrategy.HEADING_ASSISTED_SINGLE_TAG
        && solve != SolveStrategy.CONSTRAINED
        && ambiguity > .2) {
      return Status.WEAK_SINGLE_TAG;
    }
    return Status.SOLVED;
  }

  private HeadingSource headingSource() {
    if (solve == SolveStrategy.NO_SOLUTION || tagCount == 0) {
      return HeadingSource.NONE;
    }
    if (!independentHeading) {
      return HeadingSource.ASSISTED;
    }
    if (solve == SolveStrategy.MULTITAG && tagCount >= 2) {
      return HeadingSource.MULTI_TAG;
    }
    if (tagCount == 1
        && (solve == SolveStrategy.FREE_HEADING_SINGLE_TAG
            || solve == SolveStrategy.QUALIFIED_SINGLE_TAG_PNP)) {
      return HeadingSource.QUALIFIED_SINGLE_TAG;
    }
    return HeadingSource.SINGLE_TAG;
  }
}
