// 验证 Limelight 蓝方位姿载荷与原始标签字段的解析。
// 畸形长度和无效数值在解析边界拒绝，不进入定位观测。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import java.util.Arrays;
import java.util.Set;
import org.junit.jupiter.api.Test;

class LimelightFrameTest {
  private final VisionField field = new VisionField(16, 8, Set.of(1, 2));

  static double[] packet(int count, double distance, double ambiguity) {
    double[] values = new double[11 + 7 * count];
    values[0] = 2;
    values[1] = 3;
    values[5] = 30;
    values[6] = 40;
    values[7] = count;
    values[9] = distance;
    for (int i = 0; i < count; i++) {
      values[11 + 7 * i] = i + 1;
      values[17 + 7 * i] = ambiguity;
    }
    return values;
  }

  @Test
  void convertsAlpha7NanosecondsAndSubtractsLatencyExactlyOnce() {
    var frame = LimelightFrame.parse(10_000_000_000L, packet(2, 2, 0.1)).orElseThrow();
    assertEquals(9.96, frame.timestampSeconds(), 1e-9);
    assertEquals(30, frame.pose().getRotation().getDegrees(), 1e-9);
    assertEquals("", frame.rejection(field, 10));
  }

  @Test
  void rejectsMissingTagsTruncatedPacketsAndNonFiniteValues() {
    assertTrue(LimelightFrame.parse(10_000_000_000L, new double[11]).isEmpty());
    var values = packet(2, 2, 0.1);
    assertTrue(LimelightFrame.parse(10_000_000_000L, Arrays.copyOf(values, 11)).isEmpty());
    values[0] = Double.NaN;
    assertTrue(LimelightFrame.parse(10_000_000_000L, values).isEmpty());
  }

  @Test
  void rejectsBadLatencyFractionalCountsAndDuplicateIds() {
    var values = packet(2, 2, 0.1);
    values[6] = -1;
    assertTrue(LimelightFrame.parse(1, values).isEmpty());
    values[6] = 40;
    values[7] = 1.5;
    assertTrue(LimelightFrame.parse(1, values).isEmpty());
    values[7] = 2;
    values[18] = 1;
    assertTrue(LimelightFrame.parse(1, values).isEmpty());
  }

  @Test
  void rejectsStaleFutureUnknownAndOffFieldObservations() {
    var frame = LimelightFrame.parse(10_000_000_000L, packet(2, 2, 0.1)).orElseThrow();
    assertEquals("TimestampOutOfRange", frame.rejection(field, 11));
    assertEquals("TimestampOutOfRange", frame.rejection(field, 9));
    assertEquals("UnknownTag", frame.rejection(new VisionField(16, 8, Set.of(8)), 10));
    var values = packet(2, 2, 0.1);
    values[0] = 18;
    assertEquals(
        "OutsideField",
        LimelightFrame.parse(10_000_000_000L, values).orElseThrow().rejection(field, 10));
  }

  @Test
  void rejectsAmbiguousSingleTagsAndTilt() {
    var frame = LimelightFrame.parse(10_000_000_000L, packet(1, 2, 0.3)).orElseThrow();
    assertEquals("WeakSingleTag", frame.rejection(field, 10));
    var values = packet(2, 2, 0.1);
    values[2] = 0.8;
    assertEquals(
        "NonPlanarPose",
        LimelightFrame.parse(10_000_000_000L, values).orElseThrow().rejection(field, 10));
  }

  @Test
  void singleTagDoesNotConstrainYawAndDistantTagsHaveLessWeight() {
    var single = LimelightFrame.parse(10_000_000_000L, packet(1, 2, 0.1)).orElseThrow();
    var multi = LimelightFrame.parse(10_000_000_000L, packet(2, 2, 0.1)).orElseThrow();
    var far = LimelightFrame.parse(10_000_000_000L, packet(2, 5, 0.1)).orElseThrow();
    assertTrue(single.yawStdDev() > 10000);
    assertTrue(multi.xyStdDev() < single.xyStdDev());
    assertTrue(far.xyStdDev() > multi.xyStdDev());
  }
}
