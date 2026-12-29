// 每次仿真周期结束时最多推进一个步骤。等上次实际反馈，再提交下一次驾驶站输入。
// 动作时长使用单调时间，另有步骤超时。回调不休眠、不读写日志文件。
package frc.robot.support;

import java.util.ArrayDeque;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import sim.GamepadState;
import sim.SimDriver;
import sim.SimDriver.Mode;
import sim.SimDriver.Station;

public final class SimSession implements LogDataReceiver {
  private record Step(
      String label, Runnable start, double seconds, BooleanSupplier ready, DoubleSupplier budget) {
    Step(String label, Runnable start, double seconds, BooleanSupplier ready) {
      this(label, start, seconds, ready, () -> 12);
    }
  }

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
  private GamepadState driver = GamepadState.xbox();
  private GamepadState operator = GamepadState.UNPLUGGED;
  private final CountDownLatch finished = new CountDownLatch(1);
  private volatile boolean cancelled;
  private boolean detached;
  private String failure;

  public SimSession(SimDriver ds) {
    this.ds = ds;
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

  /** 模拟客户端在禁用时恢复缓存的选项 ID。正常选择和启动仍必须经过 SimDriver。 */
  public void restoreDisabledOption(RobotMode mode, long id) {
    steps.add(
        new Step(
            "禁用恢复 " + mode + " ID " + id,
            () -> {
              if (enabled) {
                throw new IllegalStateException("只在禁用时恢复选项");
              }

              detached = false;
              DriverStationSim.setDsAttached(true);
              DriverStationSim.setRobotMode(mode);
              DriverStationSim.setOpMode(id);
            },
            .10,
            () ->
                latest.get("DriverStation/DSAttached", false)
                    && !latest.get("DriverStation/Enabled", true)
                    && DriverStationSim.getOpMode() == id));
  }

  public void select(Mode mode, String option) {
    select(Station.BLUE, mode, option);
  }

  public void select(Station station, Mode mode, String option) {
    steps.add(
        new Step(
            "禁用选择 " + option,
            () -> {
              ds.select(station, mode, option);
              detached = false;
            },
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
            "启动所选模式",
            () -> enabled = true,
            0.06,
            () -> latest.get("DriverStation/Enabled", false)));
  }

  public void disable() {
    steps.add(
        new Step("回中禁用", this::neutralize, 0.45, () -> !latest.get("DriverStation/Enabled", true)));
  }

  private void neutralize() {
    enabled = false;
    driver = driver.neutral();
    operator = operator.neutral();
  }

  public void hold(String label, GamepadState driver, double seconds) {
    hold(label, driver, GamepadState.UNPLUGGED, seconds);
  }

  // 每个步骤给出两个端口的完整状态，等待反馈期间重复发送同一组输入。
  public void hold(String label, GamepadState driver, GamepadState operator, double seconds) {
    steps.add(
        new Step(
            label,
            () -> {
              this.driver = driver;
              this.operator = operator;
            },
            seconds,
            () -> true,
            () -> Math.max(12, seconds + 1)));
  }

  /** 模拟车手按本周期的机器人反馈连续调整摇杆，达到目标后立即回中。 */
  public void driveUntil(String label, Supplier<GamepadState> input, BooleanSupplier arrived) {
    steps.add(
        new Step(
            label,
            () -> operator = GamepadState.UNPLUGGED,
            0,
            () -> {
              if (arrived.getAsBoolean()) {
                driver = GamepadState.xbox();
                return true;
              }

              driver = input.get();
              ds.pad(0, driver);
              return false;
            }));
  }

  public void waitFor(String label, BooleanSupplier ready) {
    steps.add(new Step(label, () -> {}, 0, ready));
  }

  public void waitFor(String label, BooleanSupplier ready, DoubleSupplier budget) {
    steps.add(new Step(label, () -> {}, 0, ready, budget));
  }

  public long integer(String key) {
    return latest.get("RealOutputs/" + key, -1L);
  }

  public double number(String key) {
    return latest.get("RealOutputs/" + key, Double.NaN);
  }

  public String output(String key) {
    return latest.get("RealOutputs/" + key, "");
  }

  public boolean flag(String key) {
    return latest.get("RealOutputs/" + key, false);
  }

  public void stopAfterSteps() {
    disable();
    detach();
  }

  public void detach() {
    steps.add(
        new Step(
            "断开",
            () -> {
              ds.detach();
              detached = true;
            },
            0.25,
            () -> !latest.get("DriverStation/DSAttached", true)));
  }

  public void tick() {
    if (finished()) {
      return;
    }

    try {
      if (cancelled && failure == null) {
        throw new IllegalStateException("任务中断");
      }

      advance();
    } catch (RuntimeException e) {
      if (failure != null) {
        throw e;
      }

      failure = outcome + " " + e;
      System.err.println(failure);
      steps.clear();
      stopAfterSteps();
      current = null;
      neutralize();
      sendStepInputs();
    }
  }

  private void advance() {
    long now = System.nanoTime();
    double elapsed = (now - started) / 1e9;

    if (enabled) {
      checkEnabled.run();
    }

    if (current != null && elapsed > current.budget.getAsDouble()) {
      throw new IllegalStateException(timeoutDetails());
    }

    ticks++;

    // 周期末发出的新输入，机器人下一拍才会读取。至少等两拍再查，避免读到上一步的反馈。
    if (current == null
        || (ticks >= 2 && elapsed >= current.seconds && current.ready.getAsBoolean())) {
      current = steps.poll();

      if (current == null) {
        outcome = "完成";

        if (failure != null) {
          outcome = failure;
        }

        finished.countDown();
        return;
      }

      started = now;
      ticks = 0;
      outcome = "未完成 " + current.label;
      System.out.println("[SIM] " + current.label);
      current.start.run();
      sendStepInputs();
    } else if (!detached) {
      // HAL 保留两个端口的状态。等待期间继续发包，无需每周期重写所有轴和按钮。
      ds.send(enabled);
    }
  }

  private void sendStepInputs() {
    if (detached) {
      return;
    }

    ds.pad(0, driver);
    ds.pad(1, operator);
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

    for (String key : diagnostics) {
      var value = latest.get("RealOutputs/" + key);
      detail.append(" ").append(key).append("=");

      if (value == null) {
        detail.append("缺测");
        continue;
      }

      switch (value.type) {
        case Boolean -> detail.append(value.getBoolean());
        case Integer -> detail.append(value.getInteger());
        case Double -> detail.append(value.getDouble());
        case String -> detail.append(value.getString());
        default -> detail.append(value.type);
      }
    }

    return detail.toString();
  }
}
