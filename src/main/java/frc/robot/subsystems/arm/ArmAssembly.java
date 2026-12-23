// 按运行模式选择训练机构 IO：仿真复用真实 IO 并借出模拟端口。
// 回放不建设备。
package frc.robot.subsystems.arm;

import frc.robot.Constants.Mode;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.robotstate.PowerState;
import java.util.function.BooleanSupplier;

/** 训练机构装配：模式决定 IO，到位判据与基础动作由 Arm 持有。 */
public final class ArmAssembly {
  public record Built(Arm arm, ArmIO io) {}

  private ArmAssembly() {}

  public static Built create(
      Mode mode,
      ArmConfig config,
      BooleanSupplier enabled,
      PowerState powerState,
      TalonFXLimitWriter limitWriter) {
    ArmIO io = ioFor(mode, config, limitWriter);
    var arm = new Arm(io, config, enabled, powerState);
    return new Built(arm, io);
  }

  private static ArmIO ioFor(Mode mode, ArmConfig config, TalonFXLimitWriter limitWriter) {
    return switch (mode) {
      case SIM -> new ArmIOSim(config, limitWriter);
      // 回放由 Logger 恢复输入，不建设备。
      case REPLAY -> new ArmIO() {};
      case COMBAT_A, COMBAT_B -> throw new IllegalArgumentException("SubZero 仅供桌面仿真与回放");
    };
  }
}
