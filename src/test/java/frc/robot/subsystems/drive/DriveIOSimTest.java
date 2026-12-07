// 验证 DriveIOSim 官方 SimSwerveDrivetrain 接入：初始摆放、原生推进、控制模式与一次关闭。
package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.unmanaged.Unmanaged;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Timer;

class DriveIOSimTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void nonZeroInitialPlacementHeldAndUnaffectedByReset() {
    var io = new DriveIOSim(DriveConfig.combatA(), new Pose2d(2, 2, Rotation2d.fromDegrees(90)));
    try {
      Unmanaged.feedEnable(1);
      Timer.delay(0.1);
      io.updateInputs(new DriveIO.DriveIOInputs());

      // 非零初始摆放（2,2,90°）在推进后保持（无目标→无运动）。
      assertEquals(2, io.modelPose().getX(), 0.001);
      assertEquals(2, io.modelPose().getY(), 0.001);
      assertEquals(Math.PI / 2, io.modelPose().getRotation().getRadians(), 0.001);

      // 原生估计器 resetPose(ZERO) 不移动模型参考：模型仍为 (2,2,90°)。
      io.drivetrain.resetPose(Pose2d.ZERO);
      Unmanaged.feedEnable(1);
      Timer.delay(0.05);
      io.updateInputs(new DriveIO.DriveIOInputs());
      assertEquals(2, io.modelPose().getX(), 0.001);
      assertEquals(2, io.modelPose().getY(), 0.001);
      assertEquals(Math.PI / 2, io.modelPose().getRotation().getRadians(), 0.001);
    } finally {
      Unmanaged.feedEnable(0);
      io.close();
    }
  }

  @Test
  void nativeAdvanceAndModuleTargetsProduceTracking() {
    var config = DriveConfig.combatA();
    var io = new DriveIOSim(config, new Pose2d(2, 2, Rotation2d.fromDegrees(90)));
    var inputs = new DriveIO.DriveIOInputs();
    try {
      Unmanaged.feedEnable(1);
      Timer.delay(0.1);
      io.updateInputs(inputs);

      // 查询原生设备的 Pro 许可状态。
      assertTrue(
          io.drivetrain.getModule(0).getDriveMotor().getIsProLicensed().getValue(),
          "Drive motor should be Pro licensed");

      // 模块闭环输出类型为 Voltage。
      assertEquals(
          "Voltage",
          io.drivetrain.getModule(0).getDriveClosedLoopOutputType().toString(),
          "Drive closed loop output type should be Voltage");

      // 有效 sample-major 数组：n 样本 × 4 模块 × 9 信号时间戳。
      int n = inputs.sampleTimestamps.length;
      assertTrue(n > 0);
      assertEquals(n * 4, inputs.sampleDistancesMeters.length);
      assertEquals(n * 4, inputs.sampleAnglesRadians.length);
      assertEquals(n * 9, inputs.sampleSignalTimestamps.length);

      // 采样时间严格递增。
      for (int i = 1; i < n; i++) {
        assertTrue(inputs.sampleTimestamps[i] > inputs.sampleTimestamps[i - 1]);
      }

      // 最新 sample 时间戳与单调时钟相差 < 0.05s，覆盖时钟偏移修正。
      double latest = inputs.sampleTimestamps[n - 1];
      assertTrue(
          Math.abs(latest - Timer.getMonotonicTimestamp()) < 0.05,
          "Latest sample timestamp " + latest + " should be within 0.05s of monotonic clock");

      // 发送前进目标（1 m/s，四轮朝前）。ModuleRequest 复制四轮目标与轮力为不可变快照。
      var targets = new SwerveModuleVelocity[4];
      for (int i = 0; i < 4; i++) {
        targets[i] = new SwerveModuleVelocity(1.0, new Rotation2d());
      }
      io.setModuleTargets(targets, new double[4], new double[4]);

      // 等待物理响应：不另推进官方模型（已有 Notifier）。用单调时钟覆盖 0.5s 观察窗口，
      // 并持续续期原生使能；物理推进由已有 Notifier 完成。
      double waitDeadline = Timer.getMonotonicTimestamp() + 0.5;
      while (Timer.getMonotonicTimestamp() < waitDeadline) {
        Unmanaged.feedEnable(0.5);
        Timer.delay(0.005);
      }
      io.updateInputs(inputs);

      // Voltage 闭环 + EnableFOC=true + Pro 设备：实际控制模式为 VelocityVoltageFOC。
      assertEquals(
          "VelocityVoltageFOC",
          io.drivetrain.getModule(0).getDriveMotor().getControlMode().getValue().toString(),
          "Drive motor control mode should be VelocityVoltageFOC");

      // 四轮速度跟踪 1 m/s 目标，1±0.20 m/s。
      // 失败时附电压/电流/模型速度/电池，以区分使能缺失（电压≈0）与物理已推进但未跟踪（电压正常、速度≈0）。
      assertTrue(inputs.moduleVelocities.length >= 4);
      var modelVel = io.modelVelocity();
      for (int i = 0; i < 4; i++) {
        double v = inputs.moduleVelocities[i].velocity;
        assertTrue(
            v >= 0.80 && v <= 1.20,
            "Wheel "
                + i
                + " velocity "
                + v
                + " should be within 1±0.20 m/s"
                + " | driveVolts="
                + inputs.driveVolts[i]
                + " driveCurrentAmps="
                + inputs.driveCurrentAmps[i]
                + " modelVx="
                + modelVel.vx
                + " modelVy="
                + modelVel.vy
                + " batteryVolts="
                + inputs.batteryVolts);
      }
    } finally {
      Unmanaged.feedEnable(0);
      io.close();
    }
  }
}
