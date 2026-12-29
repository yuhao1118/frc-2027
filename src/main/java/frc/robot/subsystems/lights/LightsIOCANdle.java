// 将分区灯效映射到 CANdle 动画槽或静态像素输出。
// CAN 调用集中在此，重连后重新应用效果且只清理已分配槽。
package frc.robot.subsystems.lights;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.*;
import frc.robot.subsystems.lights.LightsConfig.Region;
import java.util.*;
import java.util.function.BooleanSupplier;
import org.wpilib.system.Timer;

/** CAN 调用集中在此；只清理已分配槽，重连触发全量重应用。 */
public class LightsIOCANdle implements LightsIO {
  private final CANdle candle;
  private final CANBus bus;
  private final LightsConfig config;
  private final Map<String, LightEffect> effects = new HashMap<>();
  private final Map<String, long[]> previousPixels = new HashMap<>();
  private final Map<String, Double> previousTime = new HashMap<>();

  private double retryAfter;
  private boolean previousConnected;
  private boolean configured;
  private final BooleanSupplier resetChecker;

  private int writes;
  private int cleared;
  private String error = "";

  public LightsIOCANdle(LightsConfig config) {
    this.config = config;
    bus = new CANBus(config.canBus());
    candle = new CANdle(config.canId(), bus);
    resetChecker = candle.getResetOccurredChecker();
  }

  @Override
  public void updateInputs(LightsIOInputs inputs) {
    boolean connected = candle.isConnected();
    boolean reset = resetChecker.getAsBoolean();

    if (reset || !previousConnected) {
      configured = false;
    }

    // 重连或重启后有界重试配置，成功时使全部动画缓存失效。
    double now = Timer.getTimestamp();

    if (connected && !configured && now >= retryAfter) {
      retryAfter = now + .5;
      var cfg = new CANdleConfiguration();
      cfg.LED.StripType = StripTypeValue.valueOf(config.channelOrder());
      cfg.LED.BrightnessScalar = config.brightness();
      var status = candle.getConfigurator().apply(cfg, .005);
      configured = status.isOK();
      error = "";

      if (!configured) {
        error = status.toString();
      }

      if (configured) {
        for (var region : config.regions()) {
          clear(region.animationSlot());
        }

        effects.clear();
        previousPixels.clear();
        previousTime.clear();
      }
    }

    inputs.connected = connected;
    inputs.configured = configured && connected;
    inputs.reset = reset || connected && !previousConnected;
    inputs.error = error;
    inputs.clearedSlots = cleared;
    inputs.writes = writes;
    previousConnected = connected;
  }

  @Override
  public void render(Region r, LightEffect effect, long[] pixels, double effectTime) {
    if (!previousConnected || !configured) {
      return;
    }

    // 同一种灯效重新开始时，参数可能完全相同。用播放时间回退识别这次重启，让硬件也从头播放。
    boolean changed =
        !effect.equals(effects.get(r.name()))
            || effectTime < previousTime.getOrDefault(r.name(), -1.0);
    previousTime.put(r.name(), effectTime);
    boolean applied;

    if (effect.hardwareAnimation()) {
      if (!changed) {
        return;
      }

      applied = renderAnimation(r, effect);
    } else {
      applied = renderPixels(r, pixels, changed);
    }

    if (applied) {
      effects.put(r.name(), effect);
      previousPixels.put(r.name(), pixels.clone());
    }
  }

  private boolean renderAnimation(Region r, LightEffect effect) {
    clear(r.animationSlot());
    var color = color(effect.foreground());

    var status =
        switch (effect.kind()) {
          case BLINK ->
              candle.setControl(
                  new StrobeAnimation(r.start(), r.start() + r.count() - 1)
                      .withSlot(r.animationSlot())
                      .withColor(color)
                      .withFrameRate(2 / effect.period()));
          default ->
              candle.setControl(
                  new LarsonAnimation(r.start(), r.start() + r.count() - 1)
                      .withSlot(r.animationSlot())
                      .withColor(color)
                      .withSize(Math.min(r.count(), effect.tail()))
                      .withBounceMode(LarsonBounceValue.Front)
                      .withFrameRate(effect.speed()));
        };

    if (!status.isOK()) {
      error = status.toString();
      effects.remove(r.name());
      return false;
    }

    writes++;
    return true;
  }

  private boolean renderPixels(Region r, long[] pixels, boolean changed) {
    if (changed) {
      clear(r.animationSlot());
    }

    if (!changed && Arrays.equals(pixels, previousPixels.get(r.name()))) {
      return false;
    }

    // 合并相邻同色像素，减少静态与进度效果的 CAN 写入。
    for (int start = 0; start < pixels.length; ) {
      int end = start + 1;

      while (end < pixels.length && pixels[end] == pixels[start]) {
        end++;
      }

      long packed = pixels[start];
      var color =
          new RGBWColor(
              (int) (packed >>> 24) & 255,
              (int) (packed >>> 16) & 255,
              (int) (packed >>> 8) & 255,
              (int) packed & 255);
      var status =
          candle.setControl(
              new SolidColor(r.start() + start, r.start() + end - 1).withColor(color));

      if (!status.isOK()) {
        error = status.toString();
        previousPixels.remove(r.name());
        return false;
      }

      writes++;
      start = end;
    }

    return true;
  }

  private static RGBWColor color(LightColor c) {
    return new RGBWColor(c.red(), c.green(), c.blue(), c.white());
  }

  private void clear(int slot) {
    var status = candle.setControl(new EmptyAnimation(slot));

    if (!status.isOK()) {
      error = status.toString();
    }

    cleared++;
  }

  @Override
  public void close() {
    for (var r : config.regions()) {
      clear(r.animationSlot());
    }

    candle.close();
  }
}
