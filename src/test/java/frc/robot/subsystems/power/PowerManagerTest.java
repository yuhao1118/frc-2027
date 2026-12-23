// 注入时钟、动作与读取次数，验证电压保护、逐级恢复和回放兼容。
// 用真实 generator 核对保护时的运动请求和定位停车。
package frc.robot.subsystems.power;

import static frc.robot.subsystems.power.PowerProfile.*;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.power.PowerManager.Load;
import frc.robot.support.FakeDriveIO;
import java.util.List;
import org.junit.jupiter.api.*;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;

class PowerManagerTest {
  private final PowerState state = new PowerState();
  private double volts = 12;
  private double backup = 12;
  private double amps = 100;
  private boolean online = true;
  private int valid = 10;
  private boolean present = true;
  private int version = 1;
  private double now;
  private int reads;
  private int intents;
  private int loads;
  private PowerProfile intent = ELEVATOR_UP;
  private PowerManager manager;

  @BeforeAll
  static void init() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void setup() {
    manager =
        new PowerManager(
            (inputs, measured) -> {
              reads++;
              assertEquals(amps, measured);
              inputs.present = present;
              inputs.version = version;
              inputs.connected = online;
              inputs.voltageVolts = volts;
              inputs.controllerVolts = backup;
              inputs.totalCurrentAmps = 999;
            },
            () -> now,
            state,
            () -> {
              intents++;
              return intent;
            },
            List.of(
                () -> {
                  loads++;
                  return new Load(amps, valid, 10);
                }));
  }

  @AfterEach
  void close() {
    manager.close();
  }

  private void check(double time, PowerProfile expected) {
    now = time;
    int before = reads;
    manager.readInputs();
    assertEquals(before, intents);
    manager.publishState();
    assertEquals(before + 1, reads);
    assertEquals(reads, loads);
    assertEquals(reads, intents);
    assertEquals(expected, state.getProfile());
    assertEquals(intent, state.getSnapshot().intent());
  }

  @Test
  void positiveSupplyOnlyAndNoDuplicateFrames() {
    var supply = new double[] {1, -2, Double.NaN, 4, 5};
    var flags = new boolean[] {true, true, true, false, true};
    var drive = Load.from(supply, flags, 0, 3);
    var elevator = Load.from(supply, flags, 3, 2);
    assertEquals(new Load(6, 3, 5), drive.plus(elevator));
    for (int i = 0; i < 1000; i++) check(i / 100.0, ELEVATOR_UP);
    assertEquals(100, state.getSnapshot().motors().amps());
  }

  @Test
  void immediateCriticalAndTwoHealthySecondsPerLevel() {
    volts = 10.2;
    check(0, ELEVATOR_UP);
    volts = 10.1;
    check(.01, CRITICAL);
    volts = 12;
    check(1, CRITICAL);
    check(2.99, CRITICAL);
    check(3, CONSERVE);
    check(3.01, CONSERVE);
    check(4.99, CONSERVE);
    check(5, ELEVATOR_UP);
  }

  @Test
  void interruptedRecoveryAndRollbackCannotUnlockEarly() {
    volts = 9;
    check(0, CRITICAL);
    volts = 12;
    check(1, CRITICAL);
    volts = 11.6;
    check(2.9, CRITICAL);
    volts = 12;
    check(3, CRITICAL);
    amps = 240;
    check(5, CRITICAL);
    amps = 239;
    check(6, CRITICAL);
    check(5, CRITICAL);
    check(6.99, CRITICAL);
    valid = 9;
    check(7, CRITICAL);
    assertTrue(state.getSnapshot().missingInputs());
    valid = 10;
    intent = NORMAL;
    check(8, CRITICAL);
    check(10, CONSERVE);
    check(11, CONSERVE);
    volts = 10;
    check(12, CRITICAL);
    volts = 12;
    check(13, CRITICAL);
    check(15, CONSERVE);
    check(15.01, CONSERVE);
    check(17.02, NORMAL);
  }

  @Test
  void weakVoltageAndOverloadUseIndependentTimers() {
    volts = 11;
    amps = 264;
    check(0, ELEVATOR_UP);
    check(2, ELEVATOR_UP);
    volts = 10.9;
    check(3, ELEVATOR_UP);
    check(3.49, ELEVATOR_UP);
    check(3.5, CONSERVE);
    volts = 12;
    amps = 100;
    check(4, CONSERVE);
    check(6, ELEVATOR_UP);
    amps = 265;
    check(7, ELEVATOR_UP);
    check(7.99, ELEVATOR_UP);
    check(8, CONSERVE);
    assertEquals("OVERLOAD", state.getSnapshot().reason());
  }

  @Test
  void missingCurrentAndControllerFallback() {
    valid = 9;
    check(0, CONSERVE);
    assertEquals("MISSING_CURRENT", state.getSnapshot().reason());
    online = false;
    backup = 10;
    check(1, CRITICAL);
    assertEquals(10, state.getSnapshot().voltageVolts());
    backup = Double.NaN;
    check(2, CRITICAL);
    assertEquals("NO_VOLTAGE", state.getSnapshot().reason());
  }

  @Test
  void legacyLogsHaveNoFictitiousCurrentOrVoltageFault() {
    version = 0;
    valid = 0;
    amps = 0;
    present = false;
    volts = 0;
    check(0, ELEVATOR_UP);
    assertTrue(state.getSnapshot().missingInputs());
    present = true;
    volts = 12;
    check(1, ELEVATOR_UP);
    volts = 9;
    check(2, CRITICAL);
  }

  @Test
  void criticalDoesNotScaleVelocityAndPreservesStop() {
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);
    try (var drive =
        new Drive(io, DriveConfig.combatA(), () -> false, Timer::getTimestamp, pose, state)) {
      drive.readInputs();
      drive.publishState();
      volts = 10;
      check(0, CRITICAL);
      for (int i = 0; i < 100; i++) drive.runVelocity(new ChassisVelocities(1, 0, 0));
      assertEquals(1, io.requestedVelocity.vx, 1e-6);
      io.connected = false;
      drive.readInputs();
      drive.publishState();
      drive.runVelocity(new ChassisVelocities(1, 0, 0));
      assertTrue(io.stopped);
    }
  }

  @Test
  void missingToolCurrentAndCriticalVoltageOverrideARequestedLift() {
    var arm = new double[] {0, 25};
    var status = new boolean[] {true, true};
    manager.close();
    manager =
        new PowerManager(
            (input, current) -> {
              input.connected = true;
              input.present = true;
              input.version = 1;
              input.voltageVolts = volts;
              assertEquals(95 + arm[1], current);
            },
            () -> now,
            state,
            () -> ELEVATOR_UP,
            List.of(
                () -> new Load(95, 10, 10),
                () -> Load.from(arm, status, 0, 2),
                () -> new Load(0, 3, 3)));
    manager.readInputs();
    manager.publishState();
    assertEquals(new Load(120, 15, 15), state.getSnapshot().motors());
    assertEquals(ELEVATOR_UP, state.getProfile());
    now += .01;
    status[0] = false;
    manager.readInputs();
    manager.publishState();
    assertEquals(new Load(120, 14, 15), state.getSnapshot().motors());
    assertTrue(state.getSnapshot().missingInputs());
    assertEquals(CONSERVE, state.getProfile());
    volts = 9;
    now += .01;
    manager.readInputs();
    manager.publishState();
    assertEquals(CRITICAL, state.getProfile());
  }
}
