// 验证里程计、视觉时间对齐、历史查询及定位健康状态。
// 用明确的采样时间和观测数据检查融合，避免系统时钟依赖。
package frc.robot.localization;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.ChassisVelocities;

class LocalizationTest {
  private double now;
  private final Localization localization = new Localization(DriveConfig.combatA(), () -> now);

  private void sample(double time, double distance, double yaw) {
    now = time;
    var in = new DriveIOInputs();
    in.connected = true;
    in.odometryValid = true;
    in.pose = new Pose2d(99, 99, Rotation2d.PI); // Native diagnostic is never fused.
    in.sampleTimestamps = new double[] {time};
    in.sampleYawRadians = new double[] {yaw};
    in.sampleDistancesMeters = new double[] {distance, distance, distance, distance};
    in.sampleAnglesRadians = new double[4];
    in.sampleValid = new boolean[] {true};
    in.velocity = new ChassisVelocities(2, 0, 1);
    localization.update(in);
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
    assertEquals("Accepted", localization.observe(a, false));
    double first = localization.current().pose().getX();
    assertEquals("Accepted", localization.observe(b, false));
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
    assertEquals("BeforeReset", localization.observe(old, false));
    now = 1.03;
    var in = new DriveIOInputs();
    in.connected = true;
    in.odometryValid = true;
    in.sampleTimestamps = new double[] {1.03};
    localization.update(in);
    assertFalse(localization.healthy());
    assertTrue(localization.predict(.1).isEmpty());
  }
}
