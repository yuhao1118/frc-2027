// 6766 使用 S1 上的 CTRE PDP，12429 保留 S0 上的 REV PDH。
// 这里只放整车保护阈值，单机限额归各机构。
package frc.robot.subsystems.power;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;

record PowerConfig(CANPort port, int id, ModuleType type) {
  static final double CRITICAL_VOLTS = 10.2;
  static final double CONSERVE_VOLTS = 11;
  static final double RECOVERY_VOLTS = 11.6;
  static final double OVERLOAD_AMPS = 264;
  static final double RECOVERY_AMPS = 240;
  static final double CONSERVE_SECONDS = 0.5;
  static final double OVERLOAD_SECONDS = 1;
  static final double RECOVERY_SECONDS = 2;

  static PowerConfig combatA() {
    return new PowerConfig(CANPort.CAN_S1, 13, ModuleType.CTRE);
  }

  static PowerConfig combatB() {
    return new PowerConfig(CANPort.CAN_S0, 1, ModuleType.REV);
  }
}
