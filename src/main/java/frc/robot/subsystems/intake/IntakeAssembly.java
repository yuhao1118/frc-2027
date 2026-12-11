// intake 装配：按运行模式选 IO（SIM→IOSim, REPLAY→空, COMBAT_A/B→commissioned 才 IOPhoenix）。
package frc.robot.subsystems.intake;

import frc.robot.Constants.Mode;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/** intake 装配：模式决定 IO，目标写入与物料检测由 Intake 持有。 */
public final class IntakeAssembly {
  public record Built(Intake intake, IntakeIO io) {}

  private IntakeAssembly() {}

  public static Built create(
      Mode mode, IntakeConfig config, DoubleSupplier clock, BooleanSupplier enabled) {
    IntakeIO io = ioFor(mode, config);
    var intake = new Intake(io, config, clock, enabled);
    return new Built(intake, io);
  }

  private static IntakeIO ioFor(Mode mode, IntakeConfig config) {
    return switch (mode) {
      case SIM -> new IntakeIOSim(config);
      case REPLAY -> new IntakeIO() {};
      default -> realIO(config);
    };
  }

  // 实车硬件许可先判定；commissioned=false 不创建运动硬件。
  private static IntakeIO realIO(IntakeConfig config) {
    if (!config.commissioned()) {
      return new IntakeIO() {};
    }
    return new IntakeIOPhoenix(config);
  }
}
