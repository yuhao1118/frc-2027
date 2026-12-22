// 两台电梯控制器仍由真实 IO 配置、下发指令并读取信号。
// 模拟环境只拿到同一对控制器的设备模拟端，不能向机构下发动作。
package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;

public final class ElevatorIOSim extends ElevatorIOPhoenix {
  public record Ports(TalonFXSimState leader, TalonFXSimState follower) {}

  public ElevatorIOSim(ElevatorConfig config, TalonFXLimitWriter limitWriter) {
    super(config, limitWriter);
  }

  public Ports ports() {
    return new Ports(leader.getSimState(), follower.getSimState());
  }
}
