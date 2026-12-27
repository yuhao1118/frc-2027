// 一辆车一块电池。按前一次电流结算电量、极化和能量，再计算本次换负载的瞬时压降。
// 所有电压均保留原始计算值。耗尽或超出模型范围时由宿主记录问题并限制实际送到设备的电压。
package org.frcsim.power;

import java.util.Objects;
import java.util.function.DoubleUnaryOperator;

public final class Battery {
  /** 容量以 Ah 计。瞬时电阻含主线和接头，慢压降由一组电阻、电容近似。 */
  public record Spec(
      double capacityAh,
      double seriesOhms,
      double polarizationOhms,
      double recoverySeconds,
      DoubleUnaryOperator openCircuitVolts) {
    public Spec {
      Objects.requireNonNull(openCircuitVolts);

      if (!(capacityAh > 0
          && Double.isFinite(capacityAh)
          && seriesOhms >= 0
          && Double.isFinite(seriesOhms)
          && polarizationOhms >= 0
          && Double.isFinite(polarizationOhms)
          && recoverySeconds > 0
          && Double.isFinite(recoverySeconds))) {
        throw new IllegalArgumentException("无效的电池容量、电阻或恢复时间");
      }
    }

    /** 18 Ah AGM 练习初值。串联电阻、极化电阻、恢复时间均需按实际电池和主线测量。 */
    public static Spec agm(double seriesOhms) {
      return new Spec(18, seriesOhms, .005, 1, Battery::restingVolts);
    }
  }

  /** beforeVolts 是本时刻更换负载前的值，volts 是更换后的值。Ah 和 Wh 按本次会话累计。 */
  public record State(
      double charge,
      double openCircuitVolts,
      double slowDropVolts,
      double amps,
      double beforeVolts,
      double volts,
      double ampHours,
      double wattHours) {
    public boolean usable() {
      return charge > 0 && beforeVolts > 0 && volts > 0;
    }
  }

  private final Spec spec;
  private State state;

  public Battery(Spec spec, double initialCharge) {
    this.spec = Objects.requireNonNull(spec);

    if (!(initialCharge >= 0 && initialCharge <= 1)) {
      throw new IllegalArgumentException("初始电量应在 0 到 1 之间");
    }

    double volts = openCircuit(initialCharge);
    state = new State(initialCharge, volts, 0, 0, volts, volts, 0, 0);
  }

  public State state() {
    return state;
  }

  /** 使用同一单调时钟，每个时间段仅调用一次。传入各支路正向取电之和，不用负电流充电。 */
  public State advance(double seconds, double nextAmps) {
    if (!(seconds >= 0 && Double.isFinite(seconds) && nextAmps >= 0 && Double.isFinite(nextAmps))) {
      throw new IllegalArgumentException("时长和总电流必须有限且非负");
    }

    double oldAmps = state.amps();
    double used = oldAmps * seconds / 3600;
    double charge = Math.max(0, state.charge() - used / spec.capacityAh());
    double open = openCircuit(charge);

    // 对恒流区间用解析解，不因宿主选择 2.5 ms 或 10 ms 改变时间常数。
    double amount = -Math.expm1(-seconds / spec.recoverySeconds());
    double slow =
        state.slowDropVolts()
            + amount * (oldAmps * spec.polarizationOhms() - state.slowDropVolts());
    double before = open - slow - oldAmps * spec.seriesOhms();
    double after = open - slow - nextAmps * spec.seriesOhms();
    double ah = state.ampHours() + used;
    double wh = state.wattHours() + used * (state.volts() + before) / 2;

    if (!Double.isFinite(before)
        || !Double.isFinite(after)
        || !Double.isFinite(ah)
        || !Double.isFinite(wh)) {
      throw new IllegalArgumentException("电池积分溢出");
    }

    state = new State(charge, open, slow, nextAmps, before, after, ah, wh);
    return state;
  }

  private double openCircuit(double charge) {
    double volts = spec.openCircuitVolts().applyAsDouble(charge);

    if (!(volts > 0 && Double.isFinite(volts))) {
      throw new IllegalArgumentException("无效的开路电压");
    }

    return volts;
  }

  // 跨型号借用的静置曲线，只用于初筛。数据来源与局限见库说明。
  private static double restingVolts(double z) {
    if (z <= .25) {
      return 11.8 + .8 * z;
    }
    if (z <= .75) {
      return 12 + 1.2 * (z - .25);
    }

    return 12.6 + .8 * (z - .75);
  }
}
