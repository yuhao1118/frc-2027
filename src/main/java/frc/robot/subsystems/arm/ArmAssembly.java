// 手臂装配：按运行模式选 IO（SIM→IOSim, REPLAY→空, COMBAT_A/B→commissioned 才 IOPhoenix）。
package frc.robot.subsystems.arm;

import frc.robot.Constants.Mode;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/** 手臂装配：模式决定 IO，状态机与控制由 Arm 持有。 */
public final class ArmAssembly {
  public record Built(Arm arm, ArmIO io) {}

  private ArmAssembly() {}

  public static Built create(
      Mode mode, ArmConfig config, DoubleSupplier clock, BooleanSupplier enabled) {
    ArmIO io = ioFor(mode, config);
    var arm = new Arm(io, config, clock, enabled);
    return new Built(arm, io);
  }

  private static ArmIO ioFor(Mode mode, ArmConfig config) {
    return switch (mode) {
      case SIM -> new ArmIOSim(config);
      case REPLAY -> new ArmIO() {};
      default -> realIO(config);
    };
  }

  // 实车硬件许可先判定；commissioned=false 不创建运动硬件。
  private static ArmIO realIO(ArmConfig config) {
    if (!config.commissioned()) {
      return new ArmIO() {};
    }
    return new ArmIOPhoenix(config);
  }
}
