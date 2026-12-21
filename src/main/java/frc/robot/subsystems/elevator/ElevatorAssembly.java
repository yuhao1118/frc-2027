// 按运行模式选择电梯 IO：实车直接建真实设备，仿真用继承真实 IO 的物理仿真，回放不建设备。
package frc.robot.subsystems.elevator;

import frc.robot.Constants.Mode;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.robotstate.PowerState;
import java.util.function.BooleanSupplier;

/** 电梯装配：模式决定 IO，到位判据与基础动作由 Elevator 持有。 */
public final class ElevatorAssembly {
  public record Built(Elevator elevator, ElevatorIO io) {}

  private ElevatorAssembly() {}

  public static Built create(
      Mode mode,
      ElevatorConfig config,
      BooleanSupplier enabled,
      PowerState powerState,
      TalonFXLimitWriter limitWriter,
      ElevatorIOSim.Loads loads) {
    ElevatorIO io = ioFor(mode, config, limitWriter, loads);
    var elevator = new Elevator(io, config, enabled, powerState);
    return new Built(elevator, io);
  }

  private static ElevatorIO ioFor(
      Mode mode, ElevatorConfig config, TalonFXLimitWriter limitWriter, ElevatorIOSim.Loads loads) {
    return switch (mode) {
      case SIM -> new ElevatorIOSim(config, limitWriter, loads);
      // 回放由 Logger 恢复输入，不建设备。
      case REPLAY -> new ElevatorIO() {};
      case COMBAT_A, COMBAT_B -> new ElevatorIOPhoenix(config, limitWriter);
    };
  }
}
