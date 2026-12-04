// 按运行模式选择电梯 IO：仿真用官方 ElevatorSim，回放与实车代号用空 IO。
// 本实验不建 real 电梯 IO，实车代号电梯为空操作。
package frc.robot.subsystems.elevator;

import frc.robot.Constants.Mode;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/** 电梯装配：模式决定 IO，状态机与控制由 Elevator 持有。 */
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
      // 回放由 Logger 恢复输入；实车代号本实验不建 real 电梯 IO。
      default -> new ElevatorIO() {};
    };
  }
}
