// 验证 PoseState 的读取、初始状态和预测：输入年龄计入外推时间，越界时返回空。
// 用固定的时钟和手工构造的快照，不依赖底盘或硬件。
package frc.robot.robotstate;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.drive.DriveStateSnapshot;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class PoseStateTest {
  private double now = 1;
  private final PoseState poseState = new PoseState(() -> now);

  // 一份快照：位姿由参数给出，速度由参数给出，可用时质量记为 VISION。
  private static DriveStateSnapshot snapshot(
      Pose2d pose, ChassisVelocities velocity, double time, boolean healthy, boolean precise) {
    var quality =
        healthy ? DriveStateSnapshot.Quality.VISION : DriveStateSnapshot.Quality.UNAVAILABLE;
    return new DriveStateSnapshot(pose, velocity, time, healthy, precise, pose, quality);
  }

  // 发布一份可用的快照：位姿在原点，速度由参数给出，采样时刻等于当前时钟。
  private void publish(ChassisVelocities velocity) {
    poseState.accept(snapshot(Pose2d.ZERO, velocity, now, true, true));
  }

  @Test
  void readsMatchTheLatestSnapshot() {
    var pose = new Pose2d(2, 3, Rotation2d.CCW_90DEG);
    poseState.accept(snapshot(pose, new ChassisVelocities(1, 2, 3), 1, true, true));
    assertEquals(pose, poseState.getPose());
    assertEquals(pose.getRotation(), poseState.getRotation());
    assertEquals(1, poseState.getVelocity().vx, 1e-9);
    assertEquals(2, poseState.getVelocity().vy, 1e-9);
    assertEquals(3, poseState.getVelocity().omega, 1e-9);
    assertTrue(poseState.healthy());
    assertTrue(poseState.precise());

    poseState.accept(snapshot(Pose2d.ZERO, new ChassisVelocities(), 1.01, false, false));
    assertEquals(Pose2d.ZERO, poseState.getPose());
    assertFalse(poseState.healthy());
    assertFalse(poseState.precise());
  }

  @Test
  void beforeTheFirstSnapshotTheStateIsUnavailable() {
    assertEquals(Pose2d.ZERO, poseState.getPose());
    assertEquals(0, poseState.getVelocity().vx, 1e-9);
    assertEquals(0, poseState.getVelocity().vy, 1e-9);
    assertEquals(0, poseState.getVelocity().omega, 1e-9);
    assertFalse(poseState.healthy());
    assertFalse(poseState.precise());
    assertTrue(poseState.predict(.1).isEmpty());
  }

  @Test
  void stationaryPredictionReturnsTheCurrentPose() {
    publish(new ChassisVelocities());
    assertEquals(Pose2d.ZERO, poseState.predict(.25).orElseThrow());
  }

  @Test
  void straightLinePredictionIncludesInputAge() {
    // 速度 2 m/s 沿车头方向；采样后过了 50 ms，再预测 250 ms，外推时间合计 300 ms。
    publish(new ChassisVelocities(2, 0, 0));
    now += .05;
    var predicted = poseState.predict(.25).orElseThrow();
    assertEquals(.6, predicted.getX(), 1e-9);
    assertEquals(0, predicted.getY(), 1e-9);
    assertEquals(0, predicted.getRotation().getRadians(), 1e-9);
  }

  @Test
  void rotationOnlyPredictionTurnsInPlace() {
    publish(new ChassisVelocities(0, 0, 1));
    var predicted = poseState.predict(.25).orElseThrow();
    assertEquals(0, predicted.getX(), 1e-9);
    assertEquals(0, predicted.getY(), 1e-9);
    assertEquals(.25, predicted.getRotation().getRadians(), 1e-9);
  }

  @Test
  void combinedMotionFollowsConstantBodyVelocity() {
    // 机器人坐标速度 (2, 0, 1)：按恒定体速度积分，轨迹是一段圆弧。
    publish(new ChassisVelocities(2, 0, 1));
    var predicted = poseState.predict(.25).orElseThrow();
    assertEquals(2 * Math.sin(.25), predicted.getX(), 1e-9);
    assertEquals(2 * (1 - Math.cos(.25)), predicted.getY(), 1e-9);
    assertEquals(.25, predicted.getRotation().getRadians(), 1e-9);
  }

  @Test
  void predictionRejectsInvalidHorizonStaleInputAndUnavailableState() {
    publish(new ChassisVelocities(1, 0, 0));
    assertTrue(poseState.predict(-.01).isEmpty());
    assertTrue(poseState.predict(.251).isEmpty());
    // 上限之内可用：1 m/s 外推 250 ms。
    assertEquals(.25, poseState.predict(.25).orElseThrow().getX(), 1e-9);

    now += .101;
    assertTrue(poseState.predict(.1).isEmpty());
    now -= .101;

    poseState.accept(snapshot(Pose2d.ZERO, new ChassisVelocities(1, 0, 0), now, false, true));
    assertTrue(poseState.predict(.1).isEmpty());
  }

  @Test
  void predictionNeverChangesTheState() {
    publish(new ChassisVelocities(2, 0, 1));
    poseState.predict(.25);
    assertEquals(Pose2d.ZERO, poseState.getPose());
    assertEquals(2, poseState.getVelocity().vx, 1e-9);
    assertEquals(0, poseState.getVelocity().vy, 1e-9);
    assertEquals(1, poseState.getVelocity().omega, 1e-9);
  }
}
