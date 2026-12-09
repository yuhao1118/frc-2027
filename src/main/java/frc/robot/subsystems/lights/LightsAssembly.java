// 按运行模式选择灯效 IO，创建灯效并安装常驻任务。
// 回放不创建设备；实车代号直接创建真实硬件。
package frc.robot.subsystems.lights;

import frc.robot.Constants.Mode;
import java.util.function.DoubleSupplier;

/** 灯效装配：模式决定 IO，分区仲裁与租期由 Lights 持有。 */
public final class LightsAssembly {
  public record Built(Lights lights, LightsIO io) {}

  private LightsAssembly() {}

  public static Built create(Mode mode, LightsConfig config, DoubleSupplier clock) {
    LightsIO io = ioFor(mode, config);
    var lights = new Lights(io, config, clock);
    return new Built(lights, io);
  }

  // 四种模式各自直选 IO：实车按代号绑定对应 CANdle，SIM 用逻辑渲染器，REPLAY 空。
  private static LightsIO ioFor(Mode mode, LightsConfig config) {
    return switch (mode) {
      case SIM -> new LightsIOSim(config);
      case REPLAY -> new LightsIO() {};
      case COMBAT_A -> new LightsIOCombatA();
      case COMBAT_B -> new LightsIOCombatB();
    };
  }
}
