// 按运行模式选择灯效 IO，创建灯效并安装常驻任务。
// 回放不创建设备；实车代号未 commissioning 不创建硬件。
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

  private static LightsIO ioFor(Mode mode, LightsConfig config) {
    return switch (mode) {
      case SIM -> new LightsIOSim(config);
      case REPLAY -> new LightsIO() {};
      default -> realIO(mode, config);
    };
  }

  private static LightsIO realIO(Mode mode, LightsConfig config) {
    if (!config.commissioned()) {
      return new LightsIO() {};
    }
    return switch (mode) {
      case COMBAT_A -> new LightsIOCombatA();
      case COMBAT_B -> new LightsIOCombatB();
      default -> new LightsIO() {};
    };
  }
}
