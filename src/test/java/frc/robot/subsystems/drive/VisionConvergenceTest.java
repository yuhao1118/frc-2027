// 持续确认只按曝光时刻计数，两类观测独立累计。
// 空档、冲突以及迟到的观测不应造成提前放行。
package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

class VisionConvergenceTest {
  private final VisionConvergence convergence = new VisionConvergence();

  @Tag("vision")
  @Test
  void differentSourcesCannotPoolFrames() {
    for (int i = 0; i < 14; i++) {
      assertFalse(convergence.observe(1 + .07 * i, HeadingSource.QUALIFIED_SINGLE_TAG));
      assertFalse(convergence.observe(1.01 + .07 * i, HeadingSource.SINGLE_TAG));
      assertFalse(convergence.observe(1.02 + .07 * i, HeadingSource.ASSISTED));

      if (i >= 10) {
        assertFalse(convergence.observe(1.03 + .07 * i, HeadingSource.MULTI_TAG));
      }
    }

    assertTrue(convergence.observe(1.98, HeadingSource.QUALIFIED_SINGLE_TAG));
  }

  @Test
  void gapOfExactlyOneHundredTwentyMillisecondsIsContinuous() {
    for (int i = 0; i < 4; i++) {
      assertFalse(convergence.observe(1 + i * .12, HeadingSource.MULTI_TAG));
    }

    assertTrue(convergence.observe(1.48, HeadingSource.MULTI_TAG));
  }

  @Tag("vision")
  @Test
  void conflictBlocksSameTimestampAndOlderConflictsDoNotEraseProgress() {
    convergence.conflict(1);
    assertFalse(convergence.observe(1, HeadingSource.MULTI_TAG));

    for (int i = 1; i <= 4; i++) {
      assertFalse(convergence.observe(1 + i * .08, HeadingSource.MULTI_TAG));
    }

    convergence.conflict(1.1);
    assertTrue(convergence.observe(1.4, HeadingSource.MULTI_TAG));
  }
}
