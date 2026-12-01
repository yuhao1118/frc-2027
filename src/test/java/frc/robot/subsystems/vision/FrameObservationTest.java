// 验证统一相机观测的质量、时间和标签数合法性筛选。
// 观测数据直接构造，独立检查输入边界拒绝原因。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.localization.VisionObservation;
import java.util.*;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

class FrameObservationTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  private static FrameObservation frame(
      int cameraIndex, double time, double sync, boolean independent) {
    return new FrameObservation(
        cameraIndex,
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
        2,
        2,
        .05,
        independent,
        FrameObservation.SolveStrategy.MULTITAG);
  }

  @Test
  void equalTimeDifferentCamerasFuseOnceEachAndCorrelatedHeadingStaysTranslationOnly() {
    var accepted = new ArrayList<VisionObservation>();
    // cameras[0]="left"（带独立航向）、cameras[1]="right"；等时刻按 cameraIndex 排序后 left 在前。
    var frames = new FrameObservation[] {frame(1, 1, 0, false), frame(0, 1, 0, true)};
    var io =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs in) {
            in.frames = frames;
            in.cameras = new String[] {"left", "right"};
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
    assertEquals("TimeSyncUnavailable", frame(0, 1, 6, true).rejection(field, 1.1));
    assertEquals("TimestampOutOfRange", frame(0, 1, 0, true).rejection(field, 1.5));
    assertEquals("TimestampOutOfRange", frame(0, 1.2, 0, true).rejection(field, 1.1));
    // 缺少求解策略的观测在构造边界即拒绝（取代旧的 fromJson 畸形输入断言）。
    assertThrows(
        IllegalArgumentException.class,
        () -> new FrameObservation(0, 1, 1, 1.06, 0, 2, 3, 0, 0, 0, 0, 2, 2, .05, true, null));
    assertEquals("", frame(0, 1, 0, true).rejection(field, 1.1));
  }
}
