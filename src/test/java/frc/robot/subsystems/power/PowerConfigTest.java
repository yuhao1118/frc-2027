// 核对两台车的配电模块类型、总线与设备编号。
// 只读配置，不创建真实配电设备。
package frc.robot.subsystems.power;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;

class PowerConfigTest {
  @Test
  void combatAUsesTheChassisPdpAndCombatBKeepsItsPdh() {
    assertEquals(new PowerConfig(CANPort.CAN_S1, 13, ModuleType.CTRE), PowerConfig.combatA());
    assertEquals(new PowerConfig(CANPort.CAN_S0, 1, ModuleType.REV), PowerConfig.combatB());
  }
}
