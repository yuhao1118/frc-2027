// 摘要只汇总异常，更新顺序固定。连续相同输入复用结果，恢复时发布空列表。
// 真实手柄模式过滤另在容器测试中验证。
package frc.robot.robotstate;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.drive.DriveStateSnapshot;
import frc.robot.subsystems.elevator.Elevator.Fault;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class HealthStateTest {
  private Fault fault = Fault.DISCONNECTED;
  private List<String> cameras = List.of("left");
  private boolean disconnected = true;

  @Test
  void stableOrderAndRecovery() {
    var pose = new PoseState(() -> 0);
    var health = new HealthState(pose, () -> fault, () -> cameras, () -> disconnected);
    health.update();
    var issues = health.getIssues();
    assertEquals(
        List.of(
            "POSE_UNHEALTHY",
            "ELEVATOR_DISCONNECTED",
            "CAMERA_DISCONNECTED/left",
            "DRIVER_DISCONNECTED"),
        issues);
    health.update();
    assertSame(issues, health.getIssues());
    pose.accept(
        new DriveStateSnapshot(
            Pose2d.ZERO,
            new ChassisVelocities(),
            0,
            true,
            false,
            Pose2d.ZERO,
            DriveStateSnapshot.Quality.ODOMETRY));
    fault = Fault.NONE;
    disconnected = false;
    health.update();
    assertEquals(List.of("CAMERA_DISCONNECTED/left"), health.getIssues());
    cameras = List.of();
    health.update();
    assertTrue(health.getIssues().isEmpty());
  }
}
