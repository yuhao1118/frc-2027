// 验证统一相机帧的质量、时间和标签合法性筛选。
// 帧数据直接构造，独立检查输入边界拒绝原因。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.localization.VisionObservation;
import java.util.*;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

class CameraFrameTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  private static CameraFrame frame(String camera, double time, double sync, boolean independent) {
    return new CameraFrame(
        camera,
        1,
        time,
        time + .06,
        sync,
        2,
        3,
        0,
        0,
        0,
        0,
        new int[] {1, 2},
        2,
        .05,
        independent,
        "test");
  }

  @Test
  void equalTimeDifferentCamerasFuseOnceEachAndCorrelatedHeadingStaysTranslationOnly() {
    var accepted = new ArrayList<VisionObservation>();
    var frames =
        new String[] {frame("right", 1, 0, false).json(), frame("left", 1, 0, true).json()};
    var io =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs in) {
            in.frames = frames;
          }
        };
    try (var vision =
        new Vision(
            io, Optional.of(new VisionField(16, 8, Set.of(1, 2))), accepted::add, () -> 1.1)) {
      vision.updateInputs();
      vision.updateInputs();
      assertEquals(2, accepted.size());
      assertEquals("left", accepted.get(0).source());
      assertTrue(accepted.get(0).hasHeading());
      assertFalse(accepted.get(1).hasHeading());
    }
  }

  @Test
  void rejectsUnsynchronizedStaleFutureAndMalformedFrames() {
    var field = new VisionField(16, 8, Set.of(1, 2));
    assertEquals("TimeSyncUnavailable", frame("a", 1, 6, true).rejection(field, 1.1));
    assertEquals("TimestampOutOfRange", frame("a", 1, 0, true).rejection(field, 1.5));
    assertEquals("TimestampOutOfRange", frame("a", 1.2, 0, true).rejection(field, 1.1));
    assertThrows(IllegalArgumentException.class, () -> CameraFrame.fromJson("{}"));
    assertEquals("", frame("a", 1, 0, true).rejection(field, 1.1));
  }
}
