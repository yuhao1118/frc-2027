// 两车暂用相同的配电配置，实车接线仍需核对。
// 预算只用于软件分配，不替代设备限流。
package frc.robot.subsystems.power;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;

record PowerConfig(CANPort port, int id, ModuleType type) {
  static final double BUDGET_AMPS = 240;
  static final double IDLE_AMPS = 8;
  static final double FULL_AMPS = 120;
  static final double FLOOR_AMPS = 35;

  static PowerConfig combatA() {
    return new PowerConfig(CANPort.CAN_S0, 1, ModuleType.REV);
  }

  static PowerConfig combatB() {
    return combatA();
  }
}
