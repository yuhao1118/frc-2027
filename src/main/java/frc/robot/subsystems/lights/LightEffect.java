// 描述静态、闪烁、追逐与进度灯效的参数。
// 时间单位为秒，追逐速度为 LED 每秒，设备渲染由 IO 实现。
package frc.robot.subsystems.lights;

/** 时间参数用秒；CHASE 速度为 LED/秒。原生 chase 用弹跳光点。 */
public record LightEffect(
    Kind kind,
    LightColor foreground,
    LightColor background,
    double period,
    double dutyCycle,
    double speed,
    int tail,
    boolean reversed,
    boolean nativeAnimation) {
  public enum Kind {
    SOLID,
    BLINK,
    CHASE,
    FILL
  }

  public LightEffect {
    if (kind == null
        || foreground == null
        || background == null
        || !Double.isFinite(period)
        || period <= 0
        || !Double.isFinite(dutyCycle)
        || dutyCycle <= 0
        || dutyCycle >= 1
        || !Double.isFinite(speed)
        || speed <= 0
        || tail < 1
        || tail > 15) {
      throw new IllegalArgumentException("Invalid light effect");
    }
  }

  public static LightEffect solid(LightColor color) {
    return new LightEffect(Kind.SOLID, color, LightColor.BLACK, 1, .5, 12, 3, false, false);
  }

  public static LightEffect blink(LightColor color, double period) {
    return new LightEffect(Kind.BLINK, color, LightColor.BLACK, period, .5, 12, 3, false, true);
  }

  public static LightEffect chase(LightColor color) {
    return new LightEffect(Kind.CHASE, color, LightColor.BLACK, 1, .5, 12, 3, false, true);
  }

  public static LightEffect fill(LightColor color) {
    return new LightEffect(Kind.FILL, color, LightColor.BLACK, 1, .5, 12, 3, false, false);
  }

  public boolean hardwareAnimation() {
    return nativeAnimation
        && background.equals(LightColor.BLACK)
        && (kind == Kind.CHASE || kind == Kind.BLINK && dutyCycle == .5);
  }

  public long[] pixels(int count, boolean regionReversed, double time, double progress) {
    long[] result = new long[count];
    int fill = (int) Math.round(Math.clamp(progress, 0, 1) * count);
    int travel = Math.max(1, count - Math.min(tail, count));
    int head = chaseHead(time, travel, count);
    for (int i = 0; i < count; i++) {
      boolean on =
          switch (kind) {
            case SOLID -> true;
            case BLINK -> time % period < period * dutyCycle;
            case FILL -> i < fill;
            case CHASE -> chasePixel(i, head, count);
          };
      int physical = i;
      if (reversed ^ regionReversed) {
        physical = count - 1 - i;
      }
      LightColor color = background;
      if (on) {
        color = foreground;
      }
      result[physical] = color.packed();
    }
    return result;
  }

  private boolean chasePixel(int index, int head, int count) {
    if (nativeAnimation) {
      return index >= head && index < head + tail;
    }
    return Math.floorMod(head - index, count) < tail;
  }

  private int chaseHead(double time, int travel, int count) {
    if (nativeAnimation) {
      return (int) Math.round(Math.abs((time * speed) % (2 * travel) - travel));
    }
    return (int) Math.floor(time * speed) % count;
  }
}
