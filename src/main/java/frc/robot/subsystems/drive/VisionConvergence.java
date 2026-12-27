// 按曝光时间分别累计多标签和优质单标签的连续观测。
// FieldPoseConfirmation 先核对整组位姿，这里只判断帧数、跨度和间隔。
package frc.robot.subsystems.drive;

import frc.robot.lib.vision.AprilTagSolution.HeadingSource;

final class VisionConvergence {
  private static final double MAX_GAP_SECONDS = .12;

  private final Streak multiTag = new Streak(5, .30);
  private final Streak singleTag = new Streak(15, .80);
  private double latest = Double.NEGATIVE_INFINITY;

  /** 两类观测独立计时。同一时刻只累计一次，迟到的观测不能补足帧数。 */
  boolean observe(double time, HeadingSource source) {
    if (time <= latest) {
      return false;
    }

    var streak =
        switch (source) {
          case MULTI_TAG -> multiTag;
          case QUALIFIED_SINGLE_TAG -> singleTag;
          case NONE, ASSISTED, SINGLE_TAG -> null;
        };

    if (streak == null) {
      return false;
    }

    latest = time;
    return streak.add(time);
  }

  /** 冲突中断两类累计。记住这次曝光，避免同一时刻迟到的相机重新计数。 */
  void conflict(double time) {
    if (time >= latest) {
      clear();
      latest = time;
    }
  }

  void clear() {
    multiTag.count = 0;
    singleTag.count = 0;
    latest = Double.NEGATIVE_INFINITY;
  }

  private static final class Streak {
    private final int minimumFrames;
    private final double minimumSeconds;
    private int count;
    private double first;
    private double last;

    Streak(int minimumFrames, double minimumSeconds) {
      this.minimumFrames = minimumFrames;
      this.minimumSeconds = minimumSeconds;
    }

    boolean add(double time) {
      // 放宽一个浮点数间隔，避免刚好卡在时间边界时因舍入误差丢帧。
      if (count == 0 || time > Math.nextUp(last + MAX_GAP_SECONDS)) {
        count = 0;
        first = time;
      }

      last = time;
      count++;
      return count >= minimumFrames && time >= Math.nextDown(first + minimumSeconds);
    }
  }
}
