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
  private static final int MAX_ATTEMPTS = 5;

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

    // 失去确认后，最多只能写入两种可能值中更紧的那个。
    private OptionalDouble faultLimit = OptionalDouble.empty();
    private int failedAttempts;
    private boolean lockedUntilResync;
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

      if (code == StatusCode.RxTimeout) {
        code = read.apply(baseline);
      }

      if (code.isOK()) {
        original = baselineLimit();
        status = "BASELINE";
      } else {
        original = Double.NaN;
        status = TalonFXPower.BASELINE_FAILURE_PREFIX + code.name();

        // AdvantageScope 只显示告警正文，设备标识也要写在这里。
        alert.setText(
            "TalonFX "
                + id
                + " current limit read failed ("
                + code.name()
                + "). Limit updates blocked.");
        alert.set(true);
      }

      target = original;
      confirmed = original;
    }

    private double baselineLimit() {
      if (!baseline.SupplyCurrentLimitEnable) {
        return Double.POSITIVE_INFINITY;
      }

      return baseline.SupplyCurrentLimit;
    }

    void request(OptionalDouble cap) {
      if (!online || Double.isNaN(original)) {
        return;
      }

      double next = Math.min(original, cap.orElse(original));

      if (next != target) {
        target = next;
        generation++;
      }

      if (target == confirmed || blockedByFault()) {
        latest = null;
        return;
      }

      if (latest == null || latest.amps() != target) {
        latest = new Target(target, resetCount);
      }

      // 一次任务只做一次写入。收到失败结果后，下一次输出才把重试排到队尾。
      if (inFlight == null) {
        inFlight = worker.submit(this::writeLatest);
      }
    }

    private boolean blockedByFault() {
      if (faultLimit.isEmpty()) {
        return false;
      }

      double ceiling = faultLimit.getAsDouble();

      if (target > ceiling) {
        return true;
      }

      return target == ceiling && failedAttempts >= MAX_ATTEMPTS;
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
      boolean disabledAfterFailure = faultLimit.isPresent() && nowDisabled && !disabled;

      if (online != connected || rebooted || disabledAfterFailure) {
        resetCount++;
        latest = null;
        confirmed = Double.NaN;
        faultLimit = OptionalDouble.empty();
        failedAttempts = 0;
        lockedUntilResync = false;
        status = "RESYNC";

        if (!connected) {
          status = "DISCONNECTED";
        }
      }

      online = connected;
      disabled = nowDisabled;
      alert.set(!online || lockedUntilResync || blockedByFault());
      inputs.limitTargetAmps[index] = target;
      inputs.limitConfirmedAmps[index] = confirmed;
      inputs.limitGeneration[index] = generation;
      inputs.limitDurationMs[index] = durationMs;
      inputs.limitStatus[index] = status;
    }

    private void collectResult() {
      if (inFlight == null || !inFlight.isDone()) {
        return;
      }

      Result result = inFlight.resultNow();
      inFlight = null;

      if (result == null || result.target().resetCount() != resetCount) {
        return;
      }

      status = result.status();
      durationMs = result.durationMs();
      double written = result.target().amps();

      if (result.ok()) {
        confirmed = written;
        failedAttempts = 0;
        faultLimit = OptionalDouble.empty();

        if (lockedUntilResync) {
          faultLimit = OptionalDouble.of(written);
        }

        return;
      }

      recordFailure(written);
    }

    private void recordFailure(double written) {
      if (!Double.isNaN(confirmed) && written > confirmed) {
        // 放宽失败时原来的低上限可能仍生效，只允许重新确认该值或继续收紧。
        faultLimit = OptionalDouble.of(confirmed);
        failedAttempts = 0;
        lockedUntilResync = true;
      } else {
        // 只统计实际写入。排队时换目标、撤回请求都不消耗尝试次数。
        if (faultLimit.isEmpty() || faultLimit.getAsDouble() != written) {
          failedAttempts = 0;
        }

        faultLimit = OptionalDouble.of(written);
        failedAttempts++;

        if (failedAttempts >= MAX_ATTEMPTS) {
          lockedUntilResync = true;
        }
      }

      confirmed = Double.NaN;
    }

    /** 唯一的后台入口。恢复原组时连同原来的使能标志一起恢复。 */
    private Result writeLatest() {
      Target writing = latest;

      if (writing == null) {
        return null;
      }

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
