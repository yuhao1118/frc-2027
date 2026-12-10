// 验证里程计、视觉时间对齐、历史查询及定位健康状态。
// 用明确的采样时间和观测数据检查融合，避免系统时钟依赖。
package frc.robot.localization;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DrivetrainObservation;
import frc.robot.subsystems.vision.VisionObservation;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.ChassisVelocities;

class LocalizationTest {
  private double now;
  private final Localization localization =
      new Localization(DriveConfig.combatA(), () -> now, () -> true);

  // 一个有效采样：四轮行驶同样的距离，航向由参数给出。
  private void sample(double time, double distance, double yaw) {
    now = time;
    localization.addDrivetrainObservation(
        new DrivetrainObservation(
            true,
            true,
            false,
            new double[] {time},
            new double[] {yaw},
            new double[] {distance, distance, distance, distance},
            new double[4],
            new boolean[] {true},
            new ChassisVelocities(2, 0, 1)));
  }

  // 形状不一致的批次：只有采样时间戳，其余数组为空。
  private void malformedBatch(double time) {
    now = time;
    localization.addDrivetrainObservation(
        new DrivetrainObservation(
            true,
            true,
            false,
            new double[] {time},
            new double[0],
            new double[0],
            new double[0],
            new boolean[0],
            new ChassisVelocities()));
  }

  @Test
  void rawDistanceIsAuthorityAndHistoryCannotClampOutOfRange() {
    sample(1, 0, 0);
    sample(1.01, .02, 0);
    assertEquals(.02, localization.current().pose().getX(), 1e-8);
    assertEquals(.01, localization.samplePose(1.005).orElseThrow().getX(), 1e-8);
    assertTrue(localization.samplePose(.99).isEmpty());
    assertTrue(localization.samplePose(1.02).isEmpty());
  }

  @Test
  void constantBodyVelocityPredictionIncludesRotationAndNeverMutatesEstimate() {
    sample(1, 0, 0);
    var predicted = localization.predict(.25).orElseThrow().pose();
    assertEquals(2 * Math.sin(.25), predicted.getX(), 1e-8);
    assertEquals(2 * (1 - Math.cos(.25)), predicted.getY(), 1e-8);
    assertEquals(.25, predicted.getRotation().getRadians(), 1e-8);
    assertEquals(Pose2d.ZERO, localization.current().pose());
    assertTrue(localization.predict(.251).isEmpty());
    now = 2;
    assertTrue(localization.predict(.1).isEmpty());
  }

  @Test
  void equalTimestampDifferentCamerasFuseIndependently() {
    sample(1, 0, 0);
    sample(1.02, 0, 0);
    var a =
        new VisionObservation(
            new Pose2d(.1, 0, Rotation2d.ZERO), 1.01, .1, 1e6, false, false, "left");
    var b =
        new VisionObservation(
            new Pose2d(.1, 0, Rotation2d.ZERO), 1.01, .1, 1e6, false, false, "right");
    assertEquals("Accepted", localization.addVisionObservation(a));
    double first = localization.current().pose().getX();
    assertEquals("Accepted", localization.addVisionObservation(b));
    assertTrue(localization.current().pose().getX() > first);
  }

  @Test
  void resetClearsHistoryAndOldObservationsAndMalformedBatchFailsClosed() {
    sample(1, 0, 0);
    localization.reset(new Pose2d(2, 3, Rotation2d.PI));
    assertTrue(localization.samplePose(1).isEmpty());
    assertEquals(2, localization.current().pose().getX());
    sample(1.02, 0, 0);
    assertEquals(2, localization.current().pose().getX());
    var old = new VisionObservation(Pose2d.ZERO, .99, .1, 1e6, false, false, "left");
    assertEquals("BeforeReset", localization.addVisionObservation(old));
    malformedBatch(1.03);
    assertFalse(localization.healthy());
    assertTrue(localization.predict(.1).isEmpty());
  }

  @Test
  void multiTagSeedsOnlyWhileDisabled() {
    // 首条合格的多标签观测在禁用时播种；使能后同样的观测只融合、不重置。
    sample(1, 0, 0);
    var observation =
        new VisionObservation(
            new Pose2d(4, 3, Rotation2d.fromDegrees(30)), 1, .1, .1, true, true, "front");
    var enabled = new Localization(DriveConfig.combatA(), () -> now, () -> false);
    enabled.addDrivetrainObservation(
        new DrivetrainObservation(
            true,
            true,
            false,
            new double[] {1},
            new double[] {0},
            new double[4],
            new double[4],
            new boolean[] {true},
            new ChassisVelocities()));
    assertEquals("Accepted", enabled.addVisionObservation(observation));
    assertFalse(enabled.current().pose().getRotation().equals(Rotation2d.fromDegrees(30)));

    assertEquals("InitialMultiTagSeed", localization.addVisionObservation(observation));
    assertEquals(Rotation2d.fromDegrees(30), localization.current().pose().getRotation());
  }
}
