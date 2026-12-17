// 全车共享一个后台写入线程，每台电机只保留最新的供电上限。
// 主线程决定目标、处理结果与故障。后台只读待写目标、调用 Phoenix 并返回结果。
package frc.robot.lib.hardware.ctre;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.OptionalDouble;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.function.Function;
import org.wpilib.util.Alert;

public final class TalonFXLimitWriter implements AutoCloseable {
  private static final double TIMEOUT_SECONDS = 0.050;
  private final ExecutorService worker;

  public TalonFXLimitWriter() {
    this(Executors.newSingleThreadExecutor(Thread.ofPlatform().name("TalonFX-Supply").factory()));
  }

  TalonFXLimitWriter(ExecutorService worker) {
    this.worker = worker;
  }

  Limit bind(TalonFX motor) {
    var config = motor.getConfigurator();
    return new Limit(
        motor.getNetwork().getName() + "/" + motor.getDeviceID(),
        config::refresh,
        group -> config.apply(group, TIMEOUT_SECONDS));
  }

  @Override
  public void close() {
    worker.shutdownNow();
    worker.close();
  }

  private record Target(double amps, long resetCount) {}

  private record Result(Target target, boolean ok, String status, double durationMs) {}

  /** 一台电机的配置和确认记录，生命周期跟随所属 IO。 */
  final class Limit implements AutoCloseable {
    private final CurrentLimitsConfigs baseline = new CurrentLimitsConfigs();
    private final Function<CurrentLimitsConfigs, StatusCode> writeGroup;
    private final Alert alert;
    // 正无穷表示原配置未启用上限，NaN 表示未知。
    private final double original;
    private double target;
    private double confirmed;
    private OptionalDouble failedAt = OptionalDouble.empty();
    private long generation;
    private long resetCount;
    private boolean online = true;
    private boolean disabled;
    private String status;
    private double durationMs;

    // 后台只读这一份可变目标。任务开始前可替换或撤回，开始后以实际写入值为准。
    private volatile Target latest;
    private Future<Result> inFlight;

    Limit(
        String id,
        Function<CurrentLimitsConfigs, StatusCode> read,
        Function<CurrentLimitsConfigs, StatusCode> apply) {
      this.writeGroup = apply;
      alert =
          new Alert(
              "Power",
              "TalonFX " + id + " supply limit fault",
              "Check current limits and CAN connection.",
              Alert.Level.HIGH);
      var code = read.apply(baseline);
      if (code == StatusCode.RxTimeout) code = read.apply(baseline);
      if (code.isOK()) {
        original = baselineLimit();
        status = "BASELINE";
      } else {
        original = Double.NaN;
        status = "BASELINE_" + code.name();
        alert.set(true);
      }
      target = original;
      confirmed = original;
    }

    private double baselineLimit() {
      if (!baseline.SupplyCurrentLimitEnable) return Double.POSITIVE_INFINITY;
      return baseline.SupplyCurrentLimit;
    }

    void request(OptionalDouble cap) {
      if (!online || Double.isNaN(original)) return;
      double next = Math.min(original, cap.orElse(original));
      if (next != target) {
        target = next;
        generation++;
      }
      boolean blocked = failedAt.isPresent() && target >= failedAt.getAsDouble();
      if (target == confirmed || blocked) {
        latest = null;
        return;
      }
      if (latest == null || latest.amps() != target) latest = new Target(target, resetCount);
      // 已经发给设备的请求不能撤回。等输入阶段收到实际结果后，下次输出再核对目标。
      if (inFlight == null) inFlight = worker.submit(this::writeLatest);
    }

    /** 主线程只取已完成的结果。重启前的写入不能确认重启后的配置。 */
    void readInputs(
        TalonFXPower.Inputs inputs,
        int index,
        boolean connected,
        boolean rebooted,
        boolean nowDisabled) {
      if (Double.isNaN(original)) {
        inputs.limitStatus[index] = status;
        return;
      }
      collectResult();
      boolean retry = failedAt.isPresent() && nowDisabled && !disabled;
      if (online != connected || rebooted || retry) {
        resetCount++;
        latest = null;
        confirmed = Double.NaN;
        failedAt = OptionalDouble.empty();
        status = "RESYNC";
        if (!connected) status = "DISCONNECTED";
      }
      online = connected;
      disabled = nowDisabled;
      alert.set(!online || failedAt.isPresent());
      inputs.limitTargetAmps[index] = target;
      inputs.limitConfirmedAmps[index] = confirmed;
      inputs.limitGeneration[index] = generation;
      inputs.limitDurationMs[index] = durationMs;
      inputs.limitStatus[index] = status;
    }

    private void collectResult() {
      if (inFlight == null || !inFlight.isDone()) return;
      Result result = inFlight.resultNow();
      inFlight = null;
      if (result == null || result.target().resetCount() != resetCount) return;
      status = result.status();
      durationMs = result.durationMs();
      double written = result.target().amps();
      if (result.ok()) {
        confirmed = written;
        if (failedAt.isPresent()) failedAt = OptionalDouble.of(written);
        return;
      }
      // 超时的写入可能已经生效，恢复前只允许比两种可能的上限都更紧的值。
      if (!Double.isNaN(confirmed)) written = Math.min(written, confirmed);
      failedAt = OptionalDouble.of(written);
      confirmed = Double.NaN;
    }

    /** 唯一的后台入口。恢复原组时连同原来的使能标志一起恢复。 */
    private Result writeLatest() {
      Target writing = latest;
      if (writing == null) return null;
      long start = System.nanoTime();
      try {
        var group = baseline.clone();
        if (writing.amps() != original) {
          group.withSupplyCurrentLimitEnable(true).withSupplyCurrentLimit(writing.amps());
        }
        var code = writeGroup.apply(group);
        return new Result(writing, code.isOK(), code.name(), (System.nanoTime() - start) / 1e6);
      } catch (RuntimeException failure) {
        return new Result(
            writing, false, failure.getClass().getSimpleName(), (System.nanoTime() - start) / 1e6);
      }
    }

    @Override
    public void close() {
      alert.close();
    }
  }
}
