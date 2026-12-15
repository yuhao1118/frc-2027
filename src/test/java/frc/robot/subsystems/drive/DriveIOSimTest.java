// 验证 DriveIOSim 官方 SimSwerveDrivetrain 接入：初始摆放、重置摆放、原生推进、控制模式与一次关闭。
package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.unmanaged.Unmanaged;
import frc.robot.robotstate.PoseState;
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

  // 等到最新样本离当前时刻 50 ms 以内：仿真里程计在程序启动后可能短暂中断，固定等待不够。
  private static void awaitFreshSamples(DriveIOSim io, DriveIO.DriveIOInputs inputs) {
    double deadline = Timer.getMonotonicTimestamp() + 2.0;
    double age = Double.POSITIVE_INFINITY;
    do {
      Unmanaged.feedEnable(0.5);
      Timer.delay(0.01);
      io.updateInputs(inputs);
      int n = inputs.sampleTimestamps.length;
      if (n > 0) {
        age = Timer.getMonotonicTimestamp() - inputs.sampleTimestamps[n - 1];
      }
    } while (age > 0.05 && Timer.getMonotonicTimestamp() < deadline);
  }

  // 等到四轮速度都落在 [min, max]：仿真物理由 Notifier 线程推进，主机负载高时推进变慢，固定等待不够。
  private static void awaitWheelSpeeds(
      DriveIOSim io, DriveIO.DriveIOInputs inputs, double min, double max, double timeoutSeconds) {
    double deadline = Timer.getMonotonicTimestamp() + timeoutSeconds;
    do {
      Unmanaged.feedEnable(0.5);
      Timer.delay(0.005);
      io.updateInputs(inputs);
    } while (!allWheelsWithin(inputs, min, max) && Timer.getMonotonicTimestamp() < deadline);
  }

  private static boolean allWheelsWithin(DriveIO.DriveIOInputs inputs, double min, double max) {
    if (inputs.moduleVelocities.length < 4) {
      return false;
    }
    for (var module : inputs.moduleVelocities) {
      if (module.velocity < min || module.velocity > max) {
        return false;
      }
    }
    return true;
  }

  @Test
  void resetPoseMovesModelAndKeepsGyroReading() {
    var io = new DriveIOSim(DriveConfig.combatA(), new Pose2d(2, 2, Rotation2d.fromDegrees(90)));
    var inputs = new DriveIO.DriveIOInputs();
    try {
      awaitFreshSamples(io, inputs);

      // 非零初始摆放（2,2,90°）在推进后保持（无目标→无运动）。
      assertEquals(2, io.modelPose().getX(), 0.001);
      assertEquals(2, io.modelPose().getY(), 0.001);
      assertEquals(Math.PI / 2, io.modelPose().getRotation().getRadians(), 0.001);
      double headingBeforeReset = inputs.rawHeading.getRadians();
      assertEquals(Math.PI / 2, headingBeforeReset, Math.toRadians(2));

      // resetPose 把模型摆到目标位姿；陀螺仪读数不随模型跳变。
      var target = new Pose2d(4, 3, Rotation2d.ZERO);
      io.resetPose(target);
      Unmanaged.feedEnable(1);
      Timer.delay(0.05);
      io.updateInputs(inputs);
      assertEquals(4, io.modelPose().getX(), 0.001);
      assertEquals(3, io.modelPose().getY(), 0.001);
      assertEquals(0, io.modelPose().getRotation().getRadians(), 0.001);
      assertEquals(headingBeforeReset, inputs.rawHeading.getRadians(), Math.toRadians(2));

      // Phoenix 原生估计器自己的 resetPose 只重置它的估计，不移动模型。
      io.drivetrain.resetPose(Pose2d.ZERO);
      Unmanaged.feedEnable(1);
      Timer.delay(0.05);
      io.updateInputs(inputs);
      assertEquals(4, io.modelPose().getX(), 0.001);
      assertEquals(3, io.modelPose().getY(), 0.001);
      assertEquals(0, io.modelPose().getRotation().getRadians(), 0.001);
    } finally {
      Unmanaged.feedEnable(0);
      io.close();
    }
  }

  @Test
  void resetPoseKeepsEstimateHeadingAtTarget() {
    var io = new DriveIOSim(DriveConfig.combatA(), new Pose2d(2, 2, Rotation2d.fromDegrees(90)));
    var poseState = new PoseState(Timer::getTimestamp);
    try (var drive =
        new Drive(io, DriveConfig.combatA(), () -> false, Timer::getTimestamp, poseState)) {
      Unmanaged.feedEnable(1);
      Timer.delay(0.1);
      drive.readInputs();

      // 陀螺仪读数停在 90°：重置后估计航向以目标位姿为准，读数没有被当成一次转向。
      drive.resetPose(new Pose2d(4, 3, Rotation2d.ZERO));
      awaitFreshSamples(io, new DriveIO.DriveIOInputs());
      drive.readInputs();
      drive.publishState();
      assertEquals(4, poseState.getPose().getX(), 0.01);
      assertEquals(3, poseState.getPose().getY(), 0.01);
      assertEquals(0, poseState.getPose().getRotation().getRadians(), Math.toRadians(2));
    } finally {
      Unmanaged.feedEnable(0);
    }
  }

  @Test
  void nativeAdvanceAndModuleTargetsProduceTracking() {
    var config = DriveConfig.combatA();
    var io = new DriveIOSim(config, new Pose2d(2, 2, Rotation2d.fromDegrees(90)));
    var inputs = new DriveIO.DriveIOInputs();
    try {
      awaitFreshSamples(io, inputs);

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

      // 等待物理响应：不另推进官方模型（已有 Notifier）。物理由 5 ms Notifier 推进，
      // 主机负载高时 Notifier 会被推迟，固定等待的时间可能不够；
      // 持续续期原生使能，直到四轮速度都进入目标范围或超时。
      awaitWheelSpeeds(io, inputs, 0.80, 1.20, 3.0);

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
