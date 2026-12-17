// 按运行模式创建配电 IO，回放只使用日志中的输入。
// 实车读取配电模块，仿真按实测供电电流计算电池电压。
package frc.robot.subsystems.power;

import frc.robot.Constants.Mode;

public final class PowerAssembly {
  private PowerAssembly() {}

  public static PowerIO createIO(Mode mode) {
    return switch (mode) {
      case COMBAT_A -> new PowerIOReal(PowerConfig.combatA());
      case COMBAT_B -> new PowerIOReal(PowerConfig.combatB());
      case SIM -> new PowerIOSim();
      case REPLAY -> (inputs, amps) -> {};
    };
  }
}
