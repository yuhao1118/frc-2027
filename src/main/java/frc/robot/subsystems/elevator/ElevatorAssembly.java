// 按运行模式选择电梯 IO：实车直接建真实设备，仿真用继承真实 IO 的物理仿真，回放不建设备。
package frc.robot.subsystems.elevator;

import frc.robot.Constants.Mode;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/** 电梯装配：模式决定 IO，到位判据与基础动作由 Elevator 持有。 */
public final class ElevatorAssembly {
  public record Built(Elevator elevator, ElevatorIO io) {}

  private ElevatorAssembly() {}

  public static Built create(
      Mode mode, ElevatorConfig config, DoubleSupplier clock, BooleanSupplier enabled) {
    ElevatorIO io = ioFor(mode, config);
    var elevator = new Elevator(io, config, clock, enabled);
    return new Built(elevator, io);
  }

  private static ElevatorIO ioFor(Mode mode, ElevatorConfig config) {
    return switch (mode) {
      case SIM -> new ElevatorIOSim(config);
      // 回放由 Logger 恢复输入，不建设备。
      case REPLAY -> new ElevatorIO() {};
      case COMBAT_A, COMBAT_B -> new ElevatorIOPhoenix(config);
    };
  }
}
