// 两个队号的测试底盘均使用 S1 上的 CTRE PDP 13。
// 这里只放整车保护阈值，单机限额归各机构。
package frc.robot.subsystems.power;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;

record PowerConfig(CANPort port, int id, ModuleType type) {
  static final double CRITICAL_VOLTS = 9.6;
  static final double CONSERVE_VOLTS = 10.2;
  static final double RECOVERY_VOLTS = 11.6;
  static final double OVERLOAD_AMPS = 264;
  static final double RECOVERY_AMPS = 240;
  static final double LOW_VOLTAGE_SECONDS = 1;
  static final double OVERLOAD_SECONDS = 1;
  static final double RECOVERY_SECONDS = 2;

  static PowerConfig combatA() {
    return new PowerConfig(CANPort.CAN_S1, 13, ModuleType.CTRE);
  }

  static PowerConfig combatB() {
    return new PowerConfig(CANPort.CAN_S1, 13, ModuleType.CTRE);
  }
}
