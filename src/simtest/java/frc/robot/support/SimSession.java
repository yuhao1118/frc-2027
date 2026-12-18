// 每次仿真周期结束时最多推进一个步骤。等上次实际反馈，再提交下一次驾驶站输入。
// 动作时长使用单调时间，另有步骤超时。回调不休眠、不读写日志文件。
package frc.robot.support;

import java.util.ArrayDeque;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogTable;
import sim.SimDriver;
import sim.SimDriver.Mode;
import sim.SimDriver.Pad;
import sim.SimDriver.Station;

public final class SimSession implements LogDataReceiver {
  private record Step(String label, Runnable start, double seconds, BooleanSupplier ready) {}

  private final ArrayDeque<Step> steps = new ArrayDeque<>();
  private final SimDriver ds;
  private volatile LogTable latest = new LogTable(0);
  private volatile String outcome = "启动未完成";
  private String[] diagnostics = {};
  private Runnable checkEnabled = () -> {};
  private Step current;
  private long started;
  private int ticks;
  private boolean enabled;
  private Pad pad = Pad.CENTER;
  private final CountDownLatch finished = new CountDownLatch(1);
  private volatile boolean cancelled;
  private boolean detached;
  private String failure;

  public SimSession(SimDriver driver) {
    ds = driver;
  }

  // 超时诊断字段和异常退出条件由各业务场景决定。
  public void reportOnTimeout(String... keys) {
    diagnostics = keys;
  }

  public void checkWhileEnabled(Runnable check) {
    checkEnabled = check;
  }

  public boolean finished() {
    return finished.getCount() == 0;
  }

  public void cancel() throws InterruptedException {
    cancelled = true;
    finished.await(2, TimeUnit.SECONDS);
  }

  @Override
  public void putTable(LogTable table) {
    latest = table;
  }

  public String outcome() {
    return outcome;
  }

  public void select(Mode mode, String option) {
    steps.add(
        new Step(
            "禁用选择 " + option,
            () -> ds.select(Station.BLUE, mode, option),
            0.25,
            () ->
                latest.get("DriverStation/DSAttached", false)
                    && !latest.get("DriverStation/Enabled", true)
                    && option.equals(latest.get("DriverStation/OpMode", ""))
                    && latest.get("Driver/Connected", false)));
  }

  public void enable() {
    steps.add(
        new Step(
            "使能", () -> enabled = true, 0.06, () -> latest.get("DriverStation/Enabled", false)));
  }

  public void disable() {
    steps.add(
        new Step(
            "回中禁用",
            () -> {
              enabled = false;
              pad = Pad.CENTER;
            },
            0.45,
            () -> !latest.get("DriverStation/Enabled", true)));
  }

  public void hold(String label, Pad state, double seconds) {
    steps.add(new Step(label, () -> pad = state, seconds, () -> true));
  }

  public void waitFor(String label, BooleanSupplier ready) {
    steps.add(new Step(label, () -> {}, 0, ready));
  }

  public String output(String key) {
    return latest.get("RealOutputs/" + key, "");
  }

  public boolean flag(String key) {
    return latest.get("RealOutputs/" + key, false);
  }

  public void stopAfterSteps() {
    disable();
    steps.add(
        new Step(
            "断开",
            () -> {
              ds.pad(0, Pad.UNPLUGGED);
              ds.detach();
              detached = true;
            },
            0.25,
            () -> !latest.get("DriverStation/DSAttached", true)));
  }

  public void tick() {
    if (finished()) return;
    try {
      if (cancelled && failure == null) throw new IllegalStateException("任务中断");
      advance();
    } catch (RuntimeException e) {
      if (failure != null) throw e;
      failure = outcome + " " + e;
      System.err.println(failure);
      steps.clear();
      stopAfterSteps();
      current = null;
      enabled = false;
      ds.pad(0, Pad.CENTER);
      ds.send(false);
    }
  }

  private void advance() {
    long now = System.nanoTime();
    double elapsed = (now - started) / 1e9;
    if (enabled) checkEnabled.run();
    if (current != null && elapsed > 12) throw new IllegalStateException(timeoutDetails());
    ticks++;
    if (current == null
        || (ticks >= 2 && elapsed >= current.seconds && current.ready.getAsBoolean())) {
      current = steps.poll();
      if (current == null) {
        outcome = "完成";
        if (failure != null) outcome = failure;
        finished.countDown();
        return;
      }
      started = now;
      ticks = 0;
      outcome = "未完成 " + current.label;
      System.out.println("[SIM] " + current.label);
      current.start.run();
    }
    if (detached) return;
    ds.pad(0, pad);
    ds.send(enabled);
  }

  private String timeoutDetails() {
    var detail =
        new StringBuilder("等待超时")
            .append(" OpMode=")
            .append(latest.get("DriverStation/OpMode", ""))
            .append(" Enabled=")
            .append(latest.get("DriverStation/Enabled", false))
            .append(" Connected=")
            .append(latest.get("Driver/Connected", false));
    for (String key : diagnostics) detail.append(" ").append(key).append("=").append(output(key));
    return detail.toString();
  }
}
