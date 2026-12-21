// 桌面上的独立配电试验。只加一条固定电流，检查配电、主控和进程恢复。
// 机构实际读回电压分别由 DriveIOSimTest 与 ElevatorResetTest 从设备信号验证。
package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.power.PowerIO.PowerIOInputs;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.RobotController;

class TrainingPowerTest {
  @BeforeAll
  static void start() {
    assertTrue(HAL.initialize());
  }

  @Test
  void halDistributionAndControllerAgreeWithoutDoubleCounting() {
    double original = RoboRioSim.getVInVoltage();
    for (double load : new double[] {150, 0}) {
      try (var source = new TrainingPower("wpilib", "nominal", load)) {
        source.connect();
        var inputs = new PowerIOInputs();
        // 保护侧传来的 100 A 已包含在设备侧，不能再叠加。
        source.updateInputs(inputs, 100);
        assertEquals(load, inputs.totalCurrentAmps);
        assertEquals(12 - .02 * load, inputs.voltageVolts, .001);
        assertEquals(inputs.voltageVolts, inputs.controllerVolts, .001);
        assertEquals(inputs.voltageVolts, RobotController.getBatteryVoltage(), .001);
      }
      assertEquals(original, RoboRioSim.getVInVoltage());
    }
  }

  @Test
  void failedAssemblyRestoresTheProcessVoltage() {
    double original = RoboRioSim.getVInVoltage();
    assertThrows(
        IllegalStateException.class,
        () -> {
          try (var supply = new TrainingPower("agm", "partial", 5)) {
            supply.connect();
            assertEquals(12.225, RobotController.getBatteryVoltage(), .001);
            supply.connect();
          }
        });
    assertEquals(original, RoboRioSim.getVInVoltage());
  }
}
