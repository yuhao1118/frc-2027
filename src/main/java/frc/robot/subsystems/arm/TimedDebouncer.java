// 简单线性去抖：需连续达标 debounceSeconds 才翻转输出，由注入时钟驱动，便于 fake clock 测试。
package frc.robot.subsystems.arm;

import java.util.function.DoubleSupplier;

/** 基于注入时钟的布尔去抖器，kBoth 上升下降都需持续达标。 */
public final class TimedDebouncer {
  private final DoubleSupplier clock;
  private final double debounceSeconds;
  private boolean baseline;
  private double sinceSec;

  public TimedDebouncer(DoubleSupplier clock, double debounceSeconds, boolean initialBaseline) {
    this.clock = clock;
    this.debounceSeconds = debounceSeconds;
    this.baseline = initialBaseline;
    this.sinceSec = clock.getAsDouble();
  }

  /** 计算去抖后的值；输入等于 baseline 时重置计时。 */
  public boolean calculate(boolean input) {
    if (input == baseline) {
      sinceSec = clock.getAsDouble();
      return baseline;
    }
    if (clock.getAsDouble() - sinceSec >= debounceSeconds) {
      baseline = input;
      sinceSec = clock.getAsDouble();
    }
    return baseline;
  }

  public boolean baseline() {
    return baseline;
  }

  public void reset(boolean baseline) {
    this.baseline = baseline;
    this.sinceSec = clock.getAsDouble();
  }
}
