// 验证里程计、视觉时间对齐、历史查询及位姿估计的健康状态。
// 用明确的采样时间和观测数据检查融合，避免系统时钟依赖；预测由 PoseStateTest 覆盖。
package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import frc.robot.subsystems.vision.VisionObservation;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.ChassisVelocities;

class DrivePoseEstimatorTest {
  private double now;
  private final DrivePoseEstimator estimator =
      new DrivePoseEstimator(DriveConfig.combatA(), () -> now, () -> true);

  @Test
  void enabledColdStartCanConvergeFromMultiTagWithoutReset() {
    var running = new DrivePoseEstimator(DriveConfig.combatA(), () -> now, () -> false);
    var actual = new Pose2d(4, 3, Rotation2d.fromDegrees(30));

    for (int i = 0; i < 300; i++) {
      now = 1 + i / 30.0;
      running.update(stoppedBatch(now));
      running.addVisionObservation(
          new VisionObservation(actual, now, .1, .3, HeadingSource.MULTI_TAG, "front"));

      if (i == 0) {
        assertFalse(running.precise());
        assertTrue(running.current().pose().getX() < 1);
      }
    }

    assertEquals(4, running.current().pose().getX(), .01);
    assertEquals(30, running.current().pose().getRotation().getDegrees(), .1);
    assertTrue(running.precise());
    assertEquals(Pose2d.ZERO, running.odometryPose());
  }

  @Test
  void visionCorrectsWheelSlipBeforeAndAfterFieldConfirmation() {
    for (boolean confirmed : new boolean[] {false, true}) {
      var running = new DrivePoseEstimator(DriveConfig.combatA(), () -> now, () -> false);
      now = 1;
      running.update(stoppedBatch(now));

      if (confirmed) {
        running.reset(Pose2d.ZERO);
      }

      // 机器人实际停在原点，四只轮子空转，里程计在 200 ms 内多算了 60 cm。
      for (int tick = 1; tick <= 10; tick++) {
        now = 1 + tick * .02;
        var slipping = stoppedBatch(now);
        Arrays.fill(slipping.sampleDistancesMeters, tick * .06);
        running.update(slipping);
      }

      assertTrue(running.healthy());
      assertEquals(.6, running.current().pose().getX(), 1e-9);
      assertEquals(confirmed, running.precise());

      // 五次曝光跨过 0.3 s，已满足帧数和时长。位置仍超差时，每帧都要纠偏。
      for (int i = 0; i < 5; i++) {
        now = 1.24 + i * .08;
        var stopped = stoppedBatch(now);
        Arrays.fill(stopped.sampleDistancesMeters, .6);
        running.update(stopped);
        double before = running.current().pose().getX();
        var sighting =
            new VisionObservation(Pose2d.ZERO, now, .1, .1, HeadingSource.MULTI_TAG, "front");

        assertEquals("Accepted", running.addVisionObservation(sighting));

        double after = running.current().pose().getX();

        assertTrue(after > 0 && after < before);
        assertEquals(confirmed, running.precise());
      }

      assertTrue(running.current().pose().getX() > .10);
      assertEquals(.6, running.odometryPose().getX(), 1e-9);
    }
  }

  private String observe(DrivePoseEstimator drive, double time, HeadingSource source) {
    now = time;
    drive.update(stoppedBatch(now));
    return drive.addVisionObservation(
        new VisionObservation(Pose2d.ZERO, now, .1, .1, source, "front"));
  }

  @Test
  void singleTagNeedsBothFifteenFramesAndEightTenthsOfASecond() {
    for (int i = 0; i < 15; i++) {
      assertEquals("Accepted", observe(estimator, 1 + i * .05, HeadingSource.QUALIFIED_SINGLE_TAG));
    }

    assertFalse(estimator.precise());

    observe(estimator, 1.75, HeadingSource.QUALIFIED_SINGLE_TAG);

    assertEquals("SingleTagConverged", observe(estimator, 1.8, HeadingSource.QUALIFIED_SINGLE_TAG));
    assertTrue(estimator.precise());

    // 跨度足够，前 14 帧仍不能确认。最后一帧也只接受部分修正。
    var running = new DrivePoseEstimator(DriveConfig.combatA(), () -> now, () -> false);

    for (int i = 0; i < 14; i++) {
      observe(running, 2 + i * .07, HeadingSource.QUALIFIED_SINGLE_TAG);
      assertFalse(running.precise());
    }

    now = 2.98;
    running.update(stoppedBatch(now));
    var close = new Pose2d(.05, 0, Rotation2d.fromDegrees(3));

    assertEquals(
        "SingleTagConverged",
        running.addVisionObservation(
            new VisionObservation(
                close, now, .1, .1, HeadingSource.QUALIFIED_SINGLE_TAG, "front")));
    assertTrue(running.precise());
    assertTrue(running.current().pose().getX() > 0 && running.current().pose().getX() < .05);
    assertEquals(Pose2d.ZERO, running.odometryPose());
  }

  @Test
  void duplicateAndLateCamerasCannotCompleteMultiTagStreak() {
    var running = new DrivePoseEstimator(DriveConfig.combatA(), () -> now, () -> false);

    // 四次曝光跨度 0.33 s，每次都在相邻轮组采样之间补齐历史。
    for (int i = 0; i < 4; i++) {
      now = 1 + .11 * i - .05;
      running.update(stoppedBatch(now));
      observe(running, 1 + .11 * i, HeadingSource.MULTI_TAG);
    }

    for (double capture : new double[] {now, now - .03, now - .11}) {
      assertEquals(
          "Accepted",
          running.addVisionObservation(
              new VisionObservation(
                  Pose2d.ZERO, capture, .1, .1, HeadingSource.MULTI_TAG, "rear")));
      assertFalse(running.precise());
    }

    assertEquals("MultiTagConverged", observe(running, 1.4, HeadingSource.MULTI_TAG));
    assertTrue(running.precise());
  }

  @Test
  void movingRobotComparesCapturePoseAcrossAngleWrap() {
    var running = new DrivePoseEstimator(DriveConfig.combatA(), () -> now, () -> false);

    // 每 40 ms 前行 20 cm。当前位姿会超差，曝光处的 179° 和 -179° 只差 2°。
    for (int i = 0; i <= 9; i++) {
      now = 1 + i * .04;
      var moved = stoppedBatch(now);
      moved.sampleYawRadians[0] = Math.toRadians(179);
      moved.sampleDistancesMeters = new double[] {.2 * i, .2 * i, .2 * i, .2 * i};
      running.update(moved);

      if (i == 0) {
        continue;
      }

      double capture = 1 + (i - 1) * .04;
      var historical = running.samplePose(capture).orElseThrow();
      var seen = new Pose2d(historical.getTranslation(), Rotation2d.fromDegrees(-179));

      assertTrue(seen.getTranslation().getDistance(running.current().pose().getTranslation()) > .1);

      var reason =
          running.addVisionObservation(
              new VisionObservation(seen, capture, .1, .1, HeadingSource.MULTI_TAG, "front"));

      if (i < 9) {
        assertFalse(running.precise());
      } else {
        assertEquals("MultiTagConverged", reason);
        assertTrue(running.precise());
      }
    }
  }

  @Test
  void staleAndFutureCapturesDoNotCount() {
    for (int i = 0; i < 32; i++) {
      sample(1 + i * .05, 0, 0);

      if (i >= 11) {
        var stale =
            new VisionObservation(
                Pose2d.ZERO, now - .51, .1, .1, HeadingSource.QUALIFIED_SINGLE_TAG, "front");
        assertEquals("Accepted", estimator.addVisionObservation(stale));
      }
    }

    assertFalse(estimator.precise());

    estimator.update(stoppedBatch(now + .003));
    var future =
        new VisionObservation(Pose2d.ZERO, now + .003, .1, .1, HeadingSource.MULTI_TAG, "front");

    assertEquals("Accepted", estimator.addVisionObservation(future));
    assertFalse(estimator.precise());
  }

  @Test
  void interruptedStreakNeedsNewEvidenceAfterRecovery() {
    for (boolean deviceReset : new boolean[] {false, true}) {
      var running = new DrivePoseEstimator(DriveConfig.combatA(), () -> now, () -> false);

      for (int i = 0; i < 4; i++) {
        observe(running, 1 + i * .08, HeadingSource.MULTI_TAG);
      }

      now = 1.26;
      var disconnected = stoppedBatch(now);
      disconnected.connected = deviceReset;
      disconnected.deviceReset = deviceReset;
      running.update(disconnected);

      assertFalse(running.healthy());

      for (int i = 0; i < 4; i++) {
        observe(running, 1.32 + i * .08, HeadingSource.MULTI_TAG);
        assertFalse(running.precise());
      }

      assertEquals("MultiTagConverged", observe(running, 1.64, HeadingSource.MULTI_TAG));
      assertTrue(running.precise());
    }
  }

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
  void equalTimestampDifferentCamerasFuseIndependently() {
    sample(1, 0, 0);
    sample(1.02, 0, 0);
    var a =
        new VisionObservation(
            new Pose2d(.1, 0, Rotation2d.ZERO), 1.01, .1, 1e6, HeadingSource.ASSISTED, "left");
    var b =
        new VisionObservation(
            new Pose2d(.1, 0, Rotation2d.ZERO), 1.01, .1, 1e6, HeadingSource.ASSISTED, "right");

    assertEquals("Accepted", estimator.addVisionObservation(a));

    double first = estimator.current().pose().getX();

    assertEquals("Accepted", estimator.addVisionObservation(b));
    assertTrue(estimator.current().pose().getX() > first);
  }

  @Test
  void disabledConflictFusesWithoutResetUntilCamerasAgree() {
    sample(1, 0, 0);
    var front =
        new VisionObservation(
            new Pose2d(4, 0, Rotation2d.ZERO), now, .1, .1, HeadingSource.MULTI_TAG, "front");
    var rear =
        new VisionObservation(
            new Pose2d(4.3, 0, Rotation2d.ZERO), now, .1, .1, HeadingSource.MULTI_TAG, "rear");

    assertEquals("Accepted", estimator.addVisionObservation(List.of(front, rear)));
    assertFalse(estimator.precise());
    assertTrue(estimator.current().pose().getX() > 0);
    assertEquals(Pose2d.ZERO, estimator.odometryPose());

    sample(1.08, 0, 0);
    var first = new VisionObservation(front.pose(), now, .1, .1, HeadingSource.MULTI_TAG, "front");
    var best =
        new VisionObservation(
            new Pose2d(4.04, 0, Rotation2d.ZERO), now, .05, .1, HeadingSource.MULTI_TAG, "rear");

    assertEquals("InitialMultiTagSeed", estimator.addVisionObservation(List.of(first, best)));
    assertTrue(estimator.precise());
    assertEquals(best.pose(), estimator.current().pose());
    assertEquals(best.pose(), estimator.odometryPose());
  }

  @Test
  void resetClearsHistoryAndOldObservationsAndMalformedBatchFailsClosed() {
    sample(1, 0, 0);
    estimator.reset(new Pose2d(2, 3, Rotation2d.PI));

    assertTrue(estimator.samplePose(1).isEmpty());
    assertEquals(2, estimator.current().pose().getX());

    sample(1.02, 0, 0);
    assertEquals(2, estimator.current().pose().getX());

    var old = new VisionObservation(Pose2d.ZERO, .99, .1, 1e6, HeadingSource.ASSISTED, "left");
    assertEquals("BeforeReset", estimator.addVisionObservation(old));

    malformedBatch(1.03);
    assertFalse(estimator.healthy());
  }

  @Test
  void odometryRecoveryNeedsANewFieldReference() {
    sample(1, 0, 0);
    estimator.reset(new Pose2d(2, 3, Rotation2d.PI));

    assertTrue(estimator.precise());

    sample(1.01, 0, 0);
    var multi = new VisionObservation(Pose2d.ZERO, 1.01, .1, .1, HeadingSource.MULTI_TAG, "left");

    assertEquals("Accepted", estimator.addVisionObservation(multi));
    assertTrue(estimator.current().pose().getX() > 1);

    now = 1.13;
    var empty = new DriveIOInputs();
    empty.connected = true;
    empty.odometryValid = true;
    estimator.update(empty);

    assertFalse(estimator.healthy());

    sample(1.14, 0, 0);

    assertTrue(estimator.healthy());
    assertFalse(estimator.precise());
    assertEquals("NoOdometryHistory", estimator.addVisionObservation(multi));

    var fresh = new VisionObservation(Pose2d.ZERO, 1.14, .1, .1, HeadingSource.MULTI_TAG, "left");

    assertEquals("InitialMultiTagSeed", estimator.addVisionObservation(fresh));
    assertTrue(estimator.precise());
    assertEquals(DriveStateSnapshot.Quality.VISION, estimator.current().quality());

    for (int i = 1; i <= 60; i++) {
      sample(1.14 + .01 * i, 0, 0);
    }

    assertEquals(DriveStateSnapshot.Quality.SEEDED, estimator.current().quality());
    assertTrue(estimator.precise());
  }

  @Test
  void runningRecheckUsesExposurePoseAndNeverTeleports() {
    var running = new DrivePoseEstimator(DriveConfig.combatA(), () -> now, () -> false);
    now = 1;
    running.update(stoppedBatch(now));
    running.reset(Pose2d.ZERO);
    var gap = new DriveIOInputs();
    gap.connected = true;
    gap.odometryValid = true;
    now = 1.12;
    running.update(gap);

    assertFalse(running.healthy());

    now = 1.13;
    running.update(stoppedBatch(now));

    assertTrue(running.healthy());
    assertFalse(running.precise());

    var close = new Pose2d(.05, 0, Rotation2d.ZERO);
    var single = new VisionObservation(close, now, .1, .1, HeadingSource.SINGLE_TAG, "left");

    assertEquals("Accepted", running.addVisionObservation(single));
    assertFalse(running.precise());

    var far =
        new VisionObservation(
            new Pose2d(.3, 0, Rotation2d.ZERO), now, .1, .1, HeadingSource.MULTI_TAG, "right");

    assertEquals("Accepted", running.addVisionObservation(far));
    assertFalse(running.precise());

    var rotated =
        new VisionObservation(
            new Pose2d(0, 0, Rotation2d.PI), now, .1, .1, HeadingSource.MULTI_TAG, "rear");

    assertEquals("Accepted", running.addVisionObservation(rotated));
    assertFalse(running.precise());

    // 车已驶离曝光点，只有与历史位姿比较才能通过。
    var check = new VisionObservation(close, now, .1, .1, HeadingSource.MULTI_TAG, "front");
    now = 1.19;
    var moved = stoppedBatch(now);
    moved.sampleDistancesMeters = new double[] {.2, .2, .2, .2};
    running.update(moved);

    assertEquals("MultiTagReconfirmed", running.addVisionObservation(check));
    assertTrue(running.precise());
    assertTrue(running.current().pose().getX() > .15);

    now = 1.20;
    var restarted = stoppedBatch(now);
    restarted.deviceReset = true;
    running.update(restarted);
    now = 1.21;
    running.update(stoppedBatch(now));
    var matching =
        new VisionObservation(
            running.current().pose(), now, .1, .1, HeadingSource.MULTI_TAG, "front");

    assertEquals("Accepted", running.addVisionObservation(matching));
    assertFalse(running.precise());
  }

  @Test
  void longGapCannotBeReconfirmedWhileDriving() {
    var running = new DrivePoseEstimator(DriveConfig.combatA(), () -> now, () -> false);
    now = 1;
    running.update(stoppedBatch(now));
    running.reset(Pose2d.ZERO);
    var gap = new DriveIOInputs();
    gap.connected = true;
    gap.odometryValid = true;
    now = 1.5;
    running.update(gap);
    now = 1.51;
    running.update(stoppedBatch(now));
    var fresh = new VisionObservation(Pose2d.ZERO, now, .1, .1, HeadingSource.MULTI_TAG, "front");

    assertEquals("Accepted", running.addVisionObservation(fresh));
    assertFalse(running.precise());
  }

  @Test
  void firstFreshBatchCannotHideAGapBetweenSamples() {
    var running = new DrivePoseEstimator(DriveConfig.combatA(), () -> now, () -> false);
    now = 1;
    running.update(stoppedBatch(now));
    running.reset(Pose2d.ZERO);
    now = 1.01;
    running.update(stoppedBatch(now));
    now = 1.12;
    running.update(stoppedBatch(now));

    assertTrue(running.healthy());
    assertFalse(running.precise());
    assertTrue(running.samplePose(1.05).isEmpty());

    // 没有在 .5 s 时恰好执行一次空周期，首批恢复样本也应能区分长中断。
    now = 1.63;
    running.update(stoppedBatch(now));
    var fresh = new VisionObservation(Pose2d.ZERO, now, .1, .1, HeadingSource.MULTI_TAG, "front");

    assertEquals("Accepted", running.addVisionObservation(fresh));
    assertFalse(running.precise());
  }

  @Test
  void oldMultiTagMayFuseButCannotInitialize() {
    sample(1, 0, 0);

    for (int i = 1; i <= 50; i++) {
      sample(1 + .01 * i, 0, 0);
    }

    var old = new VisionObservation(Pose2d.ZERO, 1, .1, .1, HeadingSource.MULTI_TAG, "left");

    assertEquals("Accepted", estimator.addVisionObservation(old));
    assertFalse(estimator.precise());
  }

  @Test
  void multiTagSeedsOnlyWhileDisabled() {
    // 首条合格的多标签观测在禁用时播种，启动后同样的观测只融合。
    sample(1, 0, 0);
    var observation =
        new VisionObservation(
            new Pose2d(4, 3, Rotation2d.fromDegrees(30)),
            1,
            .1,
            .1,
            HeadingSource.MULTI_TAG,
            "front");
    var enabled = new DrivePoseEstimator(DriveConfig.combatA(), () -> now, () -> false);

    enabled.update(stoppedBatch(1));

    assertEquals("Accepted", enabled.addVisionObservation(observation));
    assertFalse(enabled.current().pose().getRotation().equals(Rotation2d.fromDegrees(30)));
    assertTrue(enabled.healthy());
    assertFalse(enabled.precise());

    assertEquals("InitialMultiTagSeed", estimator.addVisionObservation(observation));
    assertEquals(Rotation2d.fromDegrees(30), estimator.current().pose().getRotation());
  }
}
