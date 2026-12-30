// 验证 Drive 向 PoseState 发布的时机：每周期在输入阶段末尾发布一次，重置位姿时立即发布。
// 用 FakeDriveIO 和直接送入的视觉观测，不依赖调度器。
package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.vision.VisionObservation;
import frc.robot.support.FakeDriveIO;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;

class DriveStatePublishTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void publishesOnlyWhenAskedOncePerCycle() {
    var io = new FakeDriveIO();
    var poseState = new PoseState(Timer::getTimestamp);

    try (var drive =
        new Drive(io, DriveConfig.combatA(), () -> false, Timer::getTimestamp, poseState)) {
      // 读输入本身不发布：发布之前保持上一份状态。
      drive.readInputs();
      assertFalse(poseState.healthy());

      drive.publishState();
      assertTrue(poseState.healthy());

      // 设备断连后，读输入不改变已发布的状态，本周期发布时才更新。
      io.connected = false;
      drive.readInputs();

      assertTrue(poseState.healthy());

      drive.publishState();
      assertFalse(poseState.healthy());
    }
  }

  @Test
  void publishesFusedPoseAtEndOfCycleAndResetImmediately() {
    var poseState = new PoseState(Timer::getTimestamp);

    try (var drive =
        new Drive(
            new FakeDriveIO(), DriveConfig.combatA(), () -> true, Timer::getTimestamp, poseState)) {
      drive.readInputs();
      drive.publishState();

      assertEquals(new Pose2d(0, 0, Rotation2d.PI), poseState.getPose());

      // 视觉按曝光时刻融合，曝光时刻要落在已有的里程计历史之内：取两次读输入之间的时刻。
      double captureTime = Timer.getTimestamp();
      drive.readInputs();
      assertTrue(poseState.getPoseAt(captureTime).isEmpty());
      drive.publishState();
      assertTrue(poseState.getPoseAt(captureTime).isPresent());

      // 禁用时的首个多标签观测用来播种位姿；融合本身不发布。
      var observed = new Pose2d(4, 3, Rotation2d.fromDegrees(30));
      var seed =
          new VisionObservation(observed, captureTime, .1, .1, HeadingSource.MULTI_TAG, "front");

      drive.addVisionObservation(List.of(seed));
      assertEquals(new Pose2d(0, 0, Rotation2d.PI), poseState.getPose());

      drive.publishState();
      assertEquals(observed, poseState.getPose());

      // 被拒绝的观测不改变状态。
      var rejected =
          new VisionObservation(Pose2d.ZERO, 0, .1, .1, HeadingSource.MULTI_TAG, "front");
      drive.addVisionObservation(List.of(rejected));

      drive.publishState();
      assertEquals(observed, poseState.getPose());

      // 重置发生在调度阶段，立即发布。
      var pose = new Pose2d(1, 2, Rotation2d.PI);
      drive.resetPose(pose);

      assertEquals(pose, poseState.getPose());
      assertTrue(poseState.getPoseAt(captureTime).isEmpty());
    }
  }
}
