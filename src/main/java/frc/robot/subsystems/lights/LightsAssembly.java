// 按运行模式选择灯效 IO，与灯效仲裁共用同一份分区配置。
// 回放不创建设备；实车代号直接创建真实硬件。
package frc.robot.subsystems.lights;

import frc.robot.Constants.Mode;
import java.util.function.DoubleSupplier;

/** 灯效装配：模式决定 IO，分区仲裁与租期由 Lights 持有。 */
public final class LightsAssembly {
  private LightsAssembly() {}

  public static Lights create(Mode mode, LightsConfig config, DoubleSupplier clock) {
    LightsIO io =
        switch (mode) {
          case SIM -> new LightsIOSim(config);
          case REPLAY -> new LightsIO() {};
          case COMBAT_A, COMBAT_B -> new LightsIOCANdle(config);
        };
    return new Lights(io, config, clock);
  }
}
