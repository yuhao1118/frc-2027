// 验证里程计、视觉时间对齐、历史查询及位姿估计的健康状态。
// 用明确的采样时间和观测数据检查融合，避免系统时钟依赖。
package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import frc.robot.subsystems.vision.VisionObservation;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.ChassisVelocities;

class DrivePoseEstimatorTest {
  private double now;
  private final DrivePoseEstimator estimator =
      new DrivePoseEstimator(DriveConfig.combatA(), () -> now, () -> true);

  // 一个静止的有效采样：四轮距离为 0，航向为 0。
  private static DriveIOInputs stoppedBatch(double time) {
    var inputs = new DriveIOInputs();
    inputs.connected = true;
    inputs.odometryValid = true;
    inputs.sampleTimestamps = new double[] {time};
    inputs.sampleYawRadians = new double[] {0};
    inputs.sampleDistancesMeters = new double[4];
    inputs.sampleAnglesRadians = new double[4];
    inputs.sampleValid = new boolean[] {true};
    return inputs;
  }

  // 一个有效采样：四轮行驶同样的距离，航向由参数给出。
  private void sample(double time, double distance, double yaw) {
    now = time;
    var inputs = stoppedBatch(time);
    inputs.sampleYawRadians = new double[] {yaw};
    inputs.sampleDistancesMeters = new double[] {distance, distance, distance, distance};
    inputs.velocity = new ChassisVelocities(2, 0, 1);
    estimator.update(inputs);
  }

  // 形状不一致的批次：只有采样时间戳，其余数组为空。
  private void malformedBatch(double time) {
    now = time;
    var inputs = stoppedBatch(time);
    inputs.sampleYawRadians = new double[0];
    inputs.sampleDistancesMeters = new double[0];
    inputs.sampleAnglesRadians = new double[0];
    inputs.sampleValid = new boolean[0];
    estimator.update(inputs);
  }

  @Test
  void rawDistanceIsAuthorityAndHistoryCannotClampOutOfRange() {
    sample(1, 0, 0);
    sample(1.01, .02, 0);
    assertEquals(.02, estimator.current().pose().getX(), 1e-8);
    assertEquals(.01, estimator.samplePose(1.005).orElseThrow().getX(), 1e-8);
    assertTrue(estimator.samplePose(.99).isEmpty());
    assertTrue(estimator.samplePose(1.02).isEmpty());
  }

  @Test
  void constantBodyVelocityPredictionIncludesRotationAndNeverMutatesEstimate() {
    sample(1, 0, 0);
    var predicted = estimator.predict(.25).orElseThrow().pose();
    assertEquals(2 * Math.sin(.25), predicted.getX(), 1e-8);
    assertEquals(2 * (1 - Math.cos(.25)), predicted.getY(), 1e-8);
    assertEquals(.25, predicted.getRotation().getRadians(), 1e-8);
    assertEquals(Pose2d.ZERO, estimator.current().pose());
    assertTrue(estimator.predict(.251).isEmpty());
    now = 2;
    assertTrue(estimator.predict(.1).isEmpty());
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
    assertEquals("Accepted", estimator.addVisionObservation(a));
    double first = estimator.current().pose().getX();
    assertEquals("Accepted", estimator.addVisionObservation(b));
    assertTrue(estimator.current().pose().getX() > first);
  }

  @Test
  void resetClearsHistoryAndOldObservationsAndMalformedBatchFailsClosed() {
    sample(1, 0, 0);
    estimator.reset(new Pose2d(2, 3, Rotation2d.PI));
    assertTrue(estimator.samplePose(1).isEmpty());
    assertEquals(2, estimator.current().pose().getX());
    sample(1.02, 0, 0);
    assertEquals(2, estimator.current().pose().getX());
    var old = new VisionObservation(Pose2d.ZERO, .99, .1, 1e6, false, false, "left");
    assertEquals("BeforeReset", estimator.addVisionObservation(old));
    malformedBatch(1.03);
    assertFalse(estimator.healthy());
    assertTrue(estimator.predict(.1).isEmpty());
  }

  @Test
  void multiTagSeedsOnlyWhileDisabled() {
    // 首条合格的多标签观测在禁用时播种；使能后同样的观测只融合、不重置。
    sample(1, 0, 0);
    var observation =
        new VisionObservation(
            new Pose2d(4, 3, Rotation2d.fromDegrees(30)), 1, .1, .1, true, true, "front");
    var enabled = new DrivePoseEstimator(DriveConfig.combatA(), () -> now, () -> false);
    enabled.update(stoppedBatch(1));
    assertEquals("Accepted", enabled.addVisionObservation(observation));
    assertFalse(enabled.current().pose().getRotation().equals(Rotation2d.fromDegrees(30)));

    assertEquals("InitialMultiTagSeed", estimator.addVisionObservation(observation));
    assertEquals(Rotation2d.fromDegrees(30), estimator.current().pose().getRotation());
  }
}
