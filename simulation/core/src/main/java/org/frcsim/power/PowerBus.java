// 每辆车共用一条电源总线。设备提交最新电流，物理线程调用 sample 结算耗电并更新电压。
// 各路单独取正值。丢信号时保持上次有效负载并标记缺测，不能把断连当成节电。
package org.frcsim.power;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.function.DoubleSupplier;
import java.util.function.DoubleUnaryOperator;

public final class PowerBus {
  /** 一个区间结束时，更换负载前后的瞬时电压。 */
  public record Voltage(double before, double after) {}

  @FunctionalInterface
  public interface Source {
    Voltage step(double seconds, double previousAmps, double nextAmps);
  }

  public static Source dynamic(Battery cell) {
    return (dt, previous, next) -> {
      var state = cell.advance(dt, next);
      return new Voltage(state.beforeVolts(), state.volts());
    };
  }

  public static Source instantaneous(DoubleUnaryOperator voltsForAmps) {
    return (dt, previous, next) ->
        new Voltage(voltsForAmps.applyAsDouble(previous), voltsForAmps.applyAsDouble(next));
  }

  public record Reading(
      String name,
      double signedAmps,
      double drawnAmps,
      double deliveredVolts,
      double deliveredAt,
      double ageSeconds,
      boolean valid,
      double ampHours,
      double wattHours) {}

  public record Snapshot(
      double time,
      double seconds,
      Voltage voltage,
      double amps,
      double ampHours,
      double wattHours,
      boolean complete,
      List<Reading> devices) {}

  public final class Device {
    private final String name;
    private final double maxAge;
    private double signed;
    private double lastValid = Double.NaN;
    private double volts;
    private double deliveredAt = -1;
    private boolean valid;
    private double previous;
    private double ah;
    private double wh;

    private Device(String name, double maxAge) {
      this.name = name;
      this.maxAge = maxAge;
    }

    /** 在模拟设备成功接受供电后调用。电流异常与供电写入是两件事。 */
    public void publish(double acceptedVolts, double signedAmps, boolean currentValid) {
      synchronized (PowerBus.this) {
        if (!(acceptedVolts >= 0 && Double.isFinite(acceptedVolts))) {
          throw new IllegalArgumentException("模拟设备供电值无效");
        }

        double now = clock.getAsDouble();

        if (!Double.isFinite(now) || now < deliveredAt) {
          valid = false;
          return;
        }

        volts = acceptedVolts;
        deliveredAt = now;
        valid = currentValid && Double.isFinite(signedAmps);

        if (valid) {
          lastValid = now;
          signed = signedAmps;
        }
      }
    }

    private Reading settle(double now, double hours, double averageVolts) {
      ah += previous * hours;
      wh += previous * hours * averageVolts;
      previous = Math.max(0, signed);
      double age = now - lastValid;

      if (Double.isNaN(lastValid)) {
        age = -1;
      }

      boolean fresh = valid && age >= 0 && age <= maxAge + 1e-9;
      return new Reading(name, signed, previous, volts, deliveredAt, age, fresh, ah, wh);
    }
  }

  private final List<Device> devices = new ArrayList<>();
  private final DoubleSupplier clock;
  private final Source source;
  private final Device auxiliary;
  private double lastTime = Double.NaN;
  private double previousAmps;
  private double lastVolts;

  public PowerBus(DoubleSupplier clock, Source source, double auxiliaryAmps) {
    this.clock = Objects.requireNonNull(clock);
    this.source = Objects.requireNonNull(source);

    if (!(auxiliaryAmps >= 0 && Double.isFinite(auxiliaryAmps))) {
      throw new IllegalArgumentException("常驻负载无效");
    }

    auxiliary = new Device("Auxiliary", 0);
    auxiliary.signed = auxiliaryAmps;
    auxiliary.valid = true;
    previousAmps = auxiliaryAmps;
    lastVolts = source.step(0, 0, auxiliaryAmps).after();
  }

  /** 在启动设备线程前按固定顺序登记，电流失效限为两个设备周期。 */
  public Device register(String name, double periodSeconds) {
    if (!Double.isNaN(lastTime)) {
      throw new IllegalStateException("结算开始后不能增加设备");
    }
    if (name.isBlank()
        || name.equals(auxiliary.name)
        || devices.stream().anyMatch(d -> d.name.equals(name))
        || !(periodSeconds > 0 && Double.isFinite(periodSeconds))) {
      throw new IllegalArgumentException("设备名称冲突或周期无效 " + name);
    }

    var device = new Device(name, periodSeconds * 2);
    devices.add(device);
    return device;
  }

  public double volts() {
    return lastVolts;
  }

  /** 首帧不积分。时钟有问题时保留上一个有效时刻，不重复扣电。 */
  public synchronized Snapshot sample() {
    double now = clock.getAsDouble();
    boolean first = Double.isNaN(lastTime);
    boolean complete = Double.isFinite(now) && (first || now >= lastTime);
    double dt = 0;

    if (complete) {
      if (!first) {
        dt = now - lastTime;
      }

      lastTime = now;
    } else if (first) {
      now = 0;
    } else {
      now = lastTime;
    }

    double amps = auxiliary.signed;

    for (var device : devices) {
      amps += Math.max(0, device.signed);
    }

    // 刚结束的区间用旧电流和换负载前的电压结算。新电流引起的瞬时压降从下个区间才计入耗电。
    var voltage = source.step(dt, previousAmps, amps);
    double average = (lastVolts + voltage.before()) / 2;
    double hours = dt / 3600;
    var samples = new ArrayList<Reading>(devices.size() + 1);

    for (var device : devices) {
      var reading = device.settle(now, hours, average);
      complete &= reading.valid();
      samples.add(reading);
    }

    auxiliary.lastValid = auxiliary.deliveredAt = now;
    auxiliary.volts = voltage.after();
    var aux = auxiliary.settle(now, hours, average);
    samples.add(aux);
    double ah = 0;
    double wh = 0;

    for (var reading : samples) {
      ah += reading.ampHours();
      wh += reading.wattHours();
    }

    previousAmps = amps;
    lastVolts = voltage.after();
    return new Snapshot(now, dt, voltage, amps, ah, wh, complete, List.copyOf(samples));
  }
}
