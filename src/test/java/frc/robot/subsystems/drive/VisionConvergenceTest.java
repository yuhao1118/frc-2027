// 验证单标签、多标签的持续一致条件和冲突处理。
// 直接使用曝光时刻的历史位姿，时间对齐和里程计中断另由估计器测试覆盖。
package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.vision.VisionObservation;
import frc.robot.subsystems.vision.VisionObservation.HeadingSource;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class VisionConvergenceTest {
  private final VisionConvergence convergence = new VisionConvergence();

  private boolean observe(double time, HeadingSource source, double meters, double degrees) {
    var measured = new Pose2d(meters, 0, Rotation2d.fromDegrees(degrees));
    return convergence.observe(
        Pose2d.ZERO, new VisionObservation(measured, time, .1, .1, source, "front"));
  }

  @Test
  void differentSourcesCannotPoolFrames() {
    for (int i = 0; i < 14; i++) {
      assertFalse(observe(1 + .07 * i, HeadingSource.QUALIFIED_SINGLE_TAG, .05, 3));
      assertFalse(observe(1.01 + .07 * i, HeadingSource.SINGLE_TAG, 0, 0));
      assertFalse(observe(1.02 + .07 * i, HeadingSource.ASSISTED, 0, 0));
      if (i >= 10) {
        assertFalse(observe(1.03 + .07 * i, HeadingSource.MULTI_TAG, .10, 5));
      }
    }
    assertTrue(observe(1.98, HeadingSource.QUALIFIED_SINGLE_TAG, .05, 3));
  }

  @Test
  void gapOfExactlyOneHundredTwentyMillisecondsIsContinuous() {
    for (int i = 0; i < 4; i++) {
      assertFalse(observe(1 + i * .12, HeadingSource.MULTI_TAG, 0, 0));
    }
    assertTrue(observe(1.48, HeadingSource.MULTI_TAG, 0, 0));
  }

  @Test
  void conflictingSingleTagAlsoBreaksMultiTagStreak() {
    for (int i = 0; i < 4; i++) {
      assertFalse(observe(1 + .075 * i, HeadingSource.MULTI_TAG, .10, 5));
    }
    assertFalse(observe(1.27, HeadingSource.QUALIFIED_SINGLE_TAG, .051, 0));
    for (int i = 0; i < 4; i++) {
      assertFalse(observe(1.3 + .075 * i, HeadingSource.MULTI_TAG, .10, 5));
    }
    assertFalse(observe(1.6, HeadingSource.MULTI_TAG, 0, 5.01));
    for (int i = 0; i < 4; i++) {
      assertFalse(observe(2 + .075 * i, HeadingSource.MULTI_TAG, .10, 5));
    }
    assertTrue(observe(2.30, HeadingSource.MULTI_TAG, .10, 5));
  }

  @Test
  void gapOrHeadingMismatchRestartsSingleTagStreak() {
    for (int i = 0; i < 14; i++) {
      assertFalse(observe(1 + .06 * i, HeadingSource.QUALIFIED_SINGLE_TAG, 0, 0));
    }
    // 从 1.78 到 1.91 的 130 ms 缺口要从头开始。
    for (int i = 0; i < 14; i++) {
      assertFalse(observe(1.91 + .06 * i, HeadingSource.QUALIFIED_SINGLE_TAG, 0, 0));
    }
    assertFalse(observe(2.75, HeadingSource.QUALIFIED_SINGLE_TAG, 0, 3.1));
    assertFalse(observe(2.81, HeadingSource.QUALIFIED_SINGLE_TAG, 0, 0));
  }
}
