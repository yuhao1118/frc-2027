// 用同一次曝光的多台相机验证初始化、连续确认和缺样复核。
// 这里直接指定历史位姿，时间对齐及重置效果由估计器测试覆盖。
package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.subsystems.vision.VisionObservation;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class FieldPoseConfirmationTest {
  private final FieldPoseConfirmation confirmation = new FieldPoseConfirmation();

  @Test
  void disabledInitializationUsesBestMultiTagAndChecksOtherCameras() {
    var front = multiTag("front", 1, 4, .05);
    var rear = multiTag("rear", 1, 4.04, .03);
    var single =
        new VisionObservation(
            new Pose2d(4.10, 0, Rotation2d.ZERO),
            1,
            .01,
            .1,
            HeadingSource.QUALIFIED_SINGLE_TAG,
            "side");
    var conflict = confirmation.observe(List.of(front, rear, single), Pose2d.ZERO, true);

    assertFalse(conflict.initialize());
    assertFalse(confirmation.isConfirmed());

    // 历史估计远在原点。两台相机彼此吻合时，优先平移标准差更小的那台。
    for (var group : List.of(List.of(front, rear), List.of(rear, front))) {
      var decision = confirmation.observe(group, Pose2d.ZERO, true);

      assertTrue(decision.initialize());
      assertSame(rear, decision.confirmedBy());
    }

    var equal = multiTag("front", 1, 4, .03);
    assertSame(equal, confirmation.observe(List.of(rear, equal), Pose2d.ZERO, true).confirmedBy());
  }

  @Test
  void shortGapRecheckRequiresAgreementButDoesNotRevokeAnExistingConfirmation() {
    var conflict = List.of(multiTag("front", 1, .10, .1), multiTag("rear", 1, .11, .1));
    confirmation.confirm();
    confirmation.observe(conflict, Pose2d.ZERO, false);

    assertTrue(confirmation.isConfirmed());

    confirmation.interrupt(true);
    confirmation.interrupt(true);
    confirmation.observe(conflict, Pose2d.ZERO, false);

    assertFalse(confirmation.isConfirmed());

    var fresh = List.of(multiTag("front", 1.08, .10, .1), multiTag("rear", 1.08, .09, .1));
    var decision = confirmation.observe(fresh, Pose2d.ZERO, false);

    assertEquals("MultiTagReconfirmed", decision.reason());
    assertFalse(decision.initialize());
    assertTrue(confirmation.isConfirmed());
  }

  @Test
  void nonQualifyingFramesDoNotBlockOrSupplyEvidence() {
    for (int i = 0; i < 5; i++) {
      double time = 1 + i * .08;
      var far = new Pose2d(1, 0, Rotation2d.ZERO);
      var assisted = new VisionObservation(far, time, .1, .1, HeadingSource.ASSISTED, "rear");
      var ordinary = new VisionObservation(far, time, .1, .1, HeadingSource.SINGLE_TAG, "side");
      var multi = multiTag("front", time, 0, .1);

      confirmation.observe(List.of(assisted, ordinary, multi), Pose2d.ZERO, false);
      assertEquals(i == 4, confirmation.isConfirmed());
    }
  }

  @Test
  void fourExposuresWithTwoCamerasStillCountAsFour() {
    // 首尾已有 330 ms，若按相机数累计就会过早确认。
    for (int i = 0; i < 4; i++) {
      double time = 1 + .11 * i;
      var exposure = List.of(multiTag("front", time, 0, .1), multiTag("rear", time, 0, .1));

      confirmation.observe(exposure, Pose2d.ZERO, false);
      assertFalse(confirmation.isConfirmed());
    }

    assertTrue(observe(1.44, HeadingSource.MULTI_TAG, 0, 0));
  }

  @Test
  void simultaneousConflictRequiresFiveNewExposures() {
    for (int i = 0; i < 4; i++) {
      assertFalse(observe(1 + .08 * i, HeadingSource.MULTI_TAG, 0, 0));
    }

    var conflict = List.of(multiTag("front", 1.32, 0, .1), multiTag("rear", 1.32, .3, .1));
    confirmation.observe(conflict, Pose2d.ZERO, false);

    assertFalse(confirmation.isConfirmed());

    for (int i = 0; i < 4; i++) {
      assertFalse(observe(1.4 + .08 * i, HeadingSource.MULTI_TAG, 0, 0));
    }

    assertTrue(observe(1.72, HeadingSource.MULTI_TAG, 0, 0));
  }

  private static VisionObservation multiTag(String camera, double time, double x, double xyStdDev) {
    return new VisionObservation(
        new Pose2d(x, 0, Rotation2d.ZERO), time, xyStdDev, .1, HeadingSource.MULTI_TAG, camera);
  }

  private boolean observe(double time, HeadingSource source, double meters, double degrees) {
    var measured = new Pose2d(meters, 0, Rotation2d.fromDegrees(degrees));
    var observation = new VisionObservation(measured, time, .1, .1, source, "front");

    confirmation.observe(List.of(observation), Pose2d.ZERO, false);
    return confirmation.isConfirmed();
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
  void independentSourcesCannotPoolTheirFrames() {
    for (int i = 0; i < 14; i++) {
      assertFalse(observe(1 + .07 * i, HeadingSource.QUALIFIED_SINGLE_TAG, 0, 0));

      if (i >= 10) {
        assertFalse(observe(1.03 + .07 * i, HeadingSource.MULTI_TAG, 0, 0));
      }
    }

    assertTrue(observe(1.98, HeadingSource.QUALIFIED_SINGLE_TAG, 0, 0));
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
