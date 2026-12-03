// 持有灯效模块的硬件配置、分区及 A/B 标定状态。
// 分区集合不可变，效果运行状态与资源仲裁属于 Lights。
package frc.robot.subsystems.lights;

import java.util.List;

/** 不可变灯效硬件与分区配置。 */
public record LightsConfig(
    int canId,
    String canBus,
    boolean commissioned,
    double brightness,
    String channelOrder,
    List<Region> regions) {
  public record Region(String name, int start, int count, boolean reversed, int animationSlot) {}

  public LightsConfig {
    regions = List.copyOf(regions);
  }

  public static LightsConfig combatA() {
    return create(0.5, 24);
  }

  public static LightsConfig combatB() {
    return create(0.5, 24);
  }

  private static LightsConfig create(double brightness, int stripLength) {
    return new LightsConfig(
        20,
        "can_s1",
        false,
        brightness,
        "GRB",
        List.of(
            new Region("onboard", 0, 8, false, 0),
            new Region("left", 8, stripLength, false, 1),
            new Region("right", 8 + stripLength, stripLength, true, 2)));
  }
}
