// 按运行模式选择电梯 IO：实车直接建真实设备，仿真复用真实 IO 并借出模拟端口。
// 回放不建设备。
package frc.robot.subsystems.elevator;

import frc.robot.Constants.Mode;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.robotstate.PowerState;
import java.util.Optional;
import org.wpilib.driverstation.RobotState;

/** 电梯装配：模式决定 IO，到位判据与基础动作由 Elevator 持有。 */
public final class ElevatorAssembly {
  public record Built(Elevator elevator, Optional<ElevatorIOSim.Ports> ports) {}

  private ElevatorAssembly() {}

  public static Built create(
      Mode mode, ElevatorConfig config, PowerState powerState, TalonFXLimitWriter limitWriter) {
    Optional<ElevatorIOSim.Ports> ports = Optional.empty();
    ElevatorIO io =
        switch (mode) {
          case SIM -> {
            var sim = new ElevatorIOSim(config, limitWriter);
            ports = Optional.of(sim.ports());
            yield sim;
          }
          // 回放由 Logger 恢复输入，不建设备。
          case REPLAY -> new ElevatorIO() {};
          case COMBAT_A, COMBAT_B -> new ElevatorIOPhoenix(config, limitWriter);
        };
    var elevator = new Elevator(io, config, RobotState::isEnabled, powerState);
    return new Built(elevator, ports);
  }
}
