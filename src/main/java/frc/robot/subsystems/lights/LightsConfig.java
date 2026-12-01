// 持有灯效模块的硬件配置、分区及 A/B 差异，并提供模块配置的日志记录与恢复。
// 不含运行效果状态或仲裁逻辑；渲染与租期在 Lights。
package frc.robot.subsystems.lights;

import com.google.gson.Gson;
import frc.robot.util.Checksums;
import java.util.HashSet;
import java.util.List;

/** 不可变灯效硬件与分区配置；运行效果与仲裁状态属于实例。 */
public record LightsConfig(
    int canId,
    String canBus,
    boolean commissioned,
    double brightness,
    String channelOrder,
    List<Region> regions) {

  /** LED 分区：起止像素、方向与动画槽；分区不重叠，动画槽唯一。 */
  public record Region(String name, int start, int count, boolean reversed, int animationSlot) {
    public Region {
      if (name == null
          || name.isBlank()
          || start < 0
          || count <= 0
          || start + count > 400
          || animationSlot < 0
          || animationSlot > 7) {
        throw new IllegalArgumentException("LED region");
      }
    }
  }

  public LightsConfig {
    regions = List.copyOf(regions);
    if (brightness < 0 || brightness > 1 || !Double.isFinite(brightness)) {
      throw new IllegalArgumentException("Brightness");
    }
    var used = new HashSet<Integer>();
    var names = new HashSet<String>();
    var slots = new HashSet<Integer>();
    if (canId < 0
        || canId > 62
        || canBus == null
        || !List.of("RGB", "RBG", "GRB", "GBR", "BRG", "BGR", "RGBW").contains(channelOrder)) {
      throw new IllegalArgumentException("Lights hardware configuration");
    }
    for (var r : regions) {
      if (!names.add(r.name()) || !slots.add(r.animationSlot())) {
        throw new IllegalArgumentException("Duplicate LED region or animation slot");
      }
      for (int n = r.start(); n < r.start() + r.count(); n++) {
        if (!used.add(n)) {
          throw new IllegalArgumentException("Overlapping LED regions");
        }
      }
    }
  }

  public String json() {
    return new Gson().toJson(this);
  }

  public String checksum() {
    return Checksums.sha256(json());
  }

  public static LightsConfig fromJson(String json) {
    LightsConfig config;
    try {
      config = new Gson().fromJson(json, LightsConfig.class);
    } catch (RuntimeException e) {
      throw new IllegalArgumentException("Invalid saved lights config", e);
    }
    if (config == null) {
      throw new IllegalArgumentException("Invalid saved lights config: expected an object");
    }
    return config;
  }

  /** CombatA 灯效配置；当前为未标定示例。 */
  public static LightsConfig combatA() {
    return create(0.5, 24);
  }

  /** CombatB 灯效配置；参数未齐，保持未配置。 */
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
