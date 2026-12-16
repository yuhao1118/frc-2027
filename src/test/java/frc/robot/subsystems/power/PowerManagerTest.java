// 用可控时钟逐周期验证电气降级、断连与恢复。
// 底盘测试通过真实 generator 和替身 IO 检查最终输出。
package frc.robot.subsystems.power;

import static frc.robot.robotstate.PowerState.Level.*;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.FakeDriveIO;
import org.junit.jupiter.api.*;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;

class PowerManagerTest {
  private final PowerState state = new PowerState();
  private double volts = 12;
  private double current;
  private boolean connected = true;
  private boolean present = true;
  private int tick;
  private int reads;
  private PowerManager manager;

  @BeforeAll
  static void init() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void setup() {
    manager =
        new PowerManager(
            inputs -> {
              reads++;
              inputs.present = present;
              inputs.connected = connected;
              inputs.voltageVolts = 0;
              if (connected) inputs.voltageVolts = volts;
              inputs.controllerVolts = volts;
              inputs.totalCurrentAmps = current;
            },
            () -> tick / 100.0,
            () -> 120,
            state);
  }

  @AfterEach
  void close() {
    manager.close();
  }

  private void cycles(int count) {
    for (int i = 0; i < count; i++) {
      manager.update();
      tick++;
    }
    assertEquals(tick, reads);
  }

  @Test
  void requiresContinuousFaultAndRestartsRecoveryForEachLevel() {
    volts = 10;
    cycles(29);
    assertEquals(NORMAL, state.level());
    volts = 12;
    cycles(1);
    volts = 10;
    cycles(28);
    assertEquals(NORMAL, state.level());
    cycles(4);
    assertEquals(CRITICAL, state.level());
    assertEquals(.7, state.driveScale(), 1e-9);
    volts = 12;
    cycles(190);
    volts = 11.5;
    cycles(1);
    volts = 12;
    cycles(190);
    assertEquals(CRITICAL, state.level());
    cycles(15);
    assertEquals(CONSERVE, state.level());
    cycles(190);
    assertEquals(CONSERVE, state.level());
    cycles(15);
    assertEquals(NORMAL, state.level());
  }

  @Test
  void ignoresOfflineCurrentAndFallsBackToControllerVoltage() {
    current = 280;
    cycles(99);
    assertEquals(NORMAL, state.level());
    cycles(3);
    assertEquals(CONSERVE, state.level());
    connected = false;
    cycles(205);
    assertEquals(NORMAL, state.level());
    volts = 10.8;
    cycles(52);
    assertEquals(CONSERVE, state.level());
    volts = 10;
    cycles(32);
    assertEquals(CRITICAL, state.level());
  }

  @Test
  void distinguishesLegacyLogsFromInvalidLiveTelemetry() {
    present = false;
    connected = false;
    volts = 0;
    cycles(100);
    assertEquals(NORMAL, state.level());
    assertEquals(1, state.driveScale());
    present = true;
    cycles(1);
    assertEquals(CRITICAL, state.level());
  }

  @Test
  void appliesScaleBeforeWheelConstraintsAndPreservesStop() {
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);
    try (var drive =
        new Drive(io, DriveConfig.combatA(), () -> false, Timer::getTimestamp, pose, state)) {
      drive.readInputs();
      drive.publishState();
      var request = new ChassisVelocities(1, 0, 0);
      cycles(1);
      for (int i = 0; i < 100; i++) drive.runVelocity(request);
      assertEquals(1, io.requestedVelocity.vx, 1e-6);
      volts = 10;
      cycles(32);
      for (int i = 0; i < 100; i++) drive.runVelocity(request);
      assertEquals(.7, io.requestedVelocity.vx, 1e-6);
      io.connected = false;
      drive.readInputs();
      drive.publishState();
      drive.runVelocity(request);
      assertTrue(io.stopped);
    }
  }
}
