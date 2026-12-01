// 验证独立物理模型的轮力响应、真值积分及传感器生成。
// 真值不来自估计器，测试同时检查物理摆放与定位重置的边界。
package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import frc.robot.subsystems.drive.DriveIOSim;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;

class PhysicsWorldTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  private static SwerveModuleVelocity[] straight(double speed) {
    return new SwerveModuleVelocity[] {
      new SwerveModuleVelocity(speed, Rotation2d.ZERO),
      new SwerveModuleVelocity(speed, Rotation2d.ZERO),
      new SwerveModuleVelocity(speed, Rotation2d.ZERO),
      new SwerveModuleVelocity(speed, Rotation2d.ZERO)
    };
  }

  @Test
  void forceDynamicsAccelerateAndBrakeWithoutTeleportingToRequest() {
    var world = new PhysicsWorld(DriveConfig.combatA(), 1);
    world.setTargets(straight(2), new double[4], new double[4]);
    world.step(.004);
    assertTrue(world.velocity().vx > 0 && world.velocity().vx < .1);
    for (int i = 0; i < 500; i++) {
      world.step(.004);
    }
    assertEquals(2, world.velocity().vx, .04);
    assertTrue(world.pose().getX() > 3 && world.pose().getX() < 4.1);
    assertEquals(0, world.pose().getY(), 1e-9);
    world.stop();
    for (int i = 0; i < 150; i++) {
      world.step(.004);
    }
    assertEquals(0, world.velocity().vx, .02);
  }

  @Test
  void sensorRadiusBiasCannotChangePhysicalTruth() {
    var a = new PhysicsWorld(DriveConfig.combatA(), 2);
    var b = new PhysicsWorld(DriveConfig.combatA(), 2);
    var f = SensorFaults.nominal();
    b.setFaults(
        new SensorFaults(
            1.08,
            f.gyroNoiseRadians(),
            .02,
            f.supplyVolts(),
            1,
            false,
            false,
            false,
            .06,
            0,
            0,
            1.5));
    a.setTargets(straight(1), new double[4], new double[4]);
    b.setTargets(straight(1), new double[4], new double[4]);
    for (int i = 0; i < 500; i++) {
      a.step(.004);
      b.step(.004);
    }
    assertEquals(a.pose(), b.pose());
    assertEquals(a.sensorPositions()[0].distance * 1.08, b.sensorPositions()[0].distance, 1e-9);
    assertEquals(.02, b.gyro() - a.gyro(), 1e-9);
  }

  @Test
  void simulationBatchesAre250HzAndLocalizationResetDoesNotMoveTruth() {
    var clock = new AtomicReference<>(0.0);
    var profile = DriveConfig.combatA();
    var io = new DriveIOSim(profile, clock::get, 3);
    try (var drive = new Drive(io, profile, clock::get, () -> false)) {
      clock.set(.01);
      drive.readInputs();
      drive.updateLocalization();
      var truth = io.world().pose();
      drive.resetPose(new Pose2d(4, 3, Rotation2d.CCW_90DEG));
      assertEquals(truth, io.world().pose());
      var inputs = new DriveIOInputs();
      clock.set(.02);
      io.updateInputs(inputs);
      assertEquals(3, inputs.sampleTimestamps.length);
      assertEquals(.004, inputs.sampleTimestamps[1] - inputs.sampleTimestamps[0], 1e-9);
      assertEquals(12, inputs.sampleDistancesMeters.length);
      assertEquals(27, inputs.sampleSignalTimestamps.length);
    }
  }

  @Test
  void disconnectStopsProductionControlAndReconnectReseedsGenerator() {
    // 正常加速、传感器断连和恢复三个阶段使用同一物理世界。
    var time = new AtomicReference<>(0.0);
    var p = DriveConfig.combatA();
    var io = new DriveIOSim(p, time::get, 4);
    try (var drive = new Drive(io, p, time::get, () -> false)) {
      for (int i = 1; i <= 200; i++) {
        time.set(i * .01);
        drive.readInputs();
        drive.updateLocalization();
        drive.runVelocity(new ChassisVelocities(1, 0, 0));
      }
      assertTrue(io.world().velocity().vx > .9);

      var f = SensorFaults.nominal();
      io.world()
          .setFaults(new SensorFaults(1, .0003, 0, 12.5, 1, true, false, false, .06, 0, 0, 1.5));
      for (int i = 201; i <= 270; i++) {
        time.set(i * .01);
        drive.readInputs();
        drive.updateLocalization();
        drive.runVelocity(new ChassisVelocities(2, 0, 0));
      }
      assertFalse(drive.localization().healthy());
      assertEquals(0, io.world().velocity().vx, .03);

      io.world().setFaults(f);
      time.set(2.71);
      drive.readInputs();
      drive.updateLocalization();
      assertTrue(drive.localization().healthy());
      drive.runVelocity(new ChassisVelocities(1, 0, 0));
      assertTrue(Double.isFinite(io.world().driveVolts()[0]));
    }
  }
}
