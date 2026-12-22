// 用两路已知负载区分模拟配电表和主控电压。
// 通过生产 PowerIO 读回 S1 的模块，防止只写对仿真对象、设备却读错地址。
package frc.robot.subsystems.power;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.PDPSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.RobotController;

class PowerDistributionSimTest {
  @Test
  void readsSupplyAndChannelSumOnS1() {
    assertTrue(HAL.initialize());
    double previous = RobotController.getBatteryVoltage();
    var config = PowerConfig.combatA();
    var pdp = new PDPSim(config.id());
    try (var io = new PowerIOReal(config)) {
      assertTrue(pdp.getInitialized());
      pdp.setVoltage(10.6);
      RoboRioSim.setVInVoltage(10.45);
      pdp.setCurrent(0, 7.5);
      pdp.setCurrent(15, 14);
      var inputs = new PowerIO.PowerIOInputs();
      io.updateInputs(inputs, 0);
      assertTrue(inputs.connected);
      assertEquals(10.6, inputs.voltageVolts, 1e-5);
      assertEquals(10.45, inputs.controllerVolts, 1e-5);
      assertEquals(21.5, inputs.totalCurrentAmps, 1e-5);
    } finally {
      pdp.resetData();
      RoboRioSim.setVInVoltage(previous);
    }
  }
}
