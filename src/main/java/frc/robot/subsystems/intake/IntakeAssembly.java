// 按运行模式选择训练机构 IO：仿真复用真实 IO 并借出模拟端口。
// 回放不建设备。
package frc.robot.subsystems.intake;

import frc.robot.Constants.Mode;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.robotstate.PowerState;
import java.util.function.BooleanSupplier;

/** 训练机构装配：模式决定 IO，到位判据与基础动作由 Intake 持有。 */
public final class IntakeAssembly {
  public record Built(Intake intake, IntakeIO io) {}

  private IntakeAssembly() {}

  public static Built create(
      Mode mode,
      IntakeConfig config,
      BooleanSupplier enabled,
      PowerState powerState,
      TalonFXLimitWriter limitWriter) {
    IntakeIO io = ioFor(mode, config, limitWriter);
    var intake = new Intake(io, config, enabled, powerState);
    return new Built(intake, io);
  }

  private static IntakeIO ioFor(Mode mode, IntakeConfig config, TalonFXLimitWriter limitWriter) {
    return switch (mode) {
      case SIM -> new IntakeIOSim(config, limitWriter);
      // 回放由 Logger 恢复输入，不建设备。
      case REPLAY -> new IntakeIO() {};
      case COMBAT_A, COMBAT_B -> throw new IllegalArgumentException("SubZero 仅供桌面仿真与回放");
    };
  }
}
