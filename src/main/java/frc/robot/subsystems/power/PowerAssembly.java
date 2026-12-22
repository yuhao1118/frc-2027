// 按运行模式创建配电 IO，回放只使用日志中的输入。
// 实车与模拟设备使用同一条配电读取路径。
package frc.robot.subsystems.power;

import frc.robot.Constants.Mode;

public final class PowerAssembly {
  private PowerAssembly() {}

  public static int simulatedAddress() {
    return PowerConfig.combatA().id();
  }

  public static PowerIO createIO(Mode mode) {
    return switch (mode) {
      case COMBAT_A, SIM -> new PowerIOReal(PowerConfig.combatA());
      case COMBAT_B -> new PowerIOReal(PowerConfig.combatB());
      case REPLAY -> (inputs, amps) -> {};
    };
  }
}
