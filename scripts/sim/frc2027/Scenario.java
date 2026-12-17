// 每次仿真周期结束时最多推进一个步骤。等上次实际反馈，再提交下一次驾驶站输入。
// 动作时长使用单调时间，另有步骤超时。回调不休眠、不读写日志文件。
package acceptance;

import frc.robot.robotstate.PoseState;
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

final class Scenario implements LogDataReceiver {
  private record Step(String label, Runnable start, double seconds, BooleanSupplier ready) {}

  private final ArrayDeque<Step> steps = new ArrayDeque<>();
  private final String name;
  private volatile LogTable latest = new LogTable(0);
  private volatile String outcome = "启动未完成";
  private SimDriver ds;
  private Step current;
  private long started;
  private int ticks;
  private boolean enabled;
  private Pad pad = Pad.CENTER;
  private final CountDownLatch finished = new CountDownLatch(1);
  private volatile boolean cancelled;
  private boolean detached;
  private String failure;

  boolean finished() {
    return finished.getCount() == 0;
  }

  void cancel() throws InterruptedException {
    cancelled = true;
    finished.await(2, TimeUnit.SECONDS);
  }

  Scenario(String name) {
    this.name = name;
  }

  @Override
  public void putTable(LogTable table) {
    latest = table;
  }

  String outcome() {
    return outcome;
  }

  void prepare(SimDriver driver, PoseState pose) {
    ds = driver;
    if (name.equals("elevator") || name.equals("teleop")) {
      select(Mode.TELEOP, "Teleop");
      if (name.equals("elevator")) TeleopScenarios.elevator(this);
      else TeleopScenarios.drive(this, pose);
    } else {
      AutoScenarios.route(this, name, pose);
    }
    stop();
  }

  void select(Mode mode, String option) {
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

  void enable() {
    steps.add(
        new Step(
            "使能", () -> enabled = true, 0.06, () -> latest.get("DriverStation/Enabled", false)));
  }

  void disable() {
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

  void hold(String label, Pad state, double seconds) {
    steps.add(new Step(label, () -> pad = state, seconds, () -> true));
  }

  void waitFor(String label, BooleanSupplier ready) {
    steps.add(new Step(label, () -> {}, 0, ready));
  }

  String output(String key) {
    return latest.get("RealOutputs/" + key, "");
  }

  boolean flag(String key) {
    return latest.get("RealOutputs/" + key, false);
  }

  private void stop() {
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

  void tick() {
    if (finished()) return;
    try {
      if (cancelled && failure == null) throw new IllegalStateException("任务中断");
      advance();
    } catch (RuntimeException e) {
      if (failure != null) throw e;
      failure = outcome + " " + e;
      System.err.println(failure);
      steps.clear();
      stop();
      current = null;
      enabled = false;
      ds.pad(0, Pad.CENTER);
      ds.send(false);
    }
  }

  private void advance() {
    long now = System.nanoTime();
    double elapsed = (now - started) / 1e9;
    if (enabled
        && name.equals("elevator")
        && output("Superstructure/State").equals("FAULT_LATCHED"))
      throw new IllegalStateException("电梯故障 " + output("Elevator/FaultReason"));
    if (current != null && elapsed > 12)
      throw new IllegalStateException(
          "等待超时，OpMode="
              + latest.get("DriverStation/OpMode", "")
              + " Enabled="
              + latest.get("DriverStation/Enabled", false)
              + " Connected="
              + latest.get("Driver/Connected", false)
              + " Auto="
              + output("Auto/Result")
              + " "
              + output("Auto/Reason")
              + " Assist="
              + output("Assist/Result")
              + " Elevator="
              + output("Elevator/FaultReason")
              + " Request="
              + output("Superstructure/RequestStatus"));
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
}
