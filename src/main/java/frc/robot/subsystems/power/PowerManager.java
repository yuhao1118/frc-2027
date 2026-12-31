// 输入阶段用同周期电机实测值和配电电压推进保护锁。
// 调度后读取根图当前意图，保护优先，向 PowerState 发布唯一快照。
package frc.robot.subsystems.power;

import frc.robot.robotstate.PowerState;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.util.Alert;

public final class PowerManager implements AutoCloseable {
  /** 按电机汇总正向取电，保留缺测数量，回馈不能抵消其他电机的负载。 */
  public record Load(double amps, int valid, int count) {
    public static Load from(double[] supply, boolean[] valid, int start, int count) {
      int samples = 0;
      double amps = 0;

      for (int i = start; i < start + count; i++) {
        if (!valid[i] || !Double.isFinite(supply[i])) {
          continue;
        }

        amps += Math.max(0, supply[i]);
        samples++;
      }

      return new Load(amps, samples, count);
    }

    public Load plus(Load other) {
      return new Load(amps + other.amps, valid + other.valid, count + other.count);
    }

    public boolean complete() {
      return count > 0 && valid == count;
    }
  }

  public record Snapshot(
      PowerProfile intent,
      PowerProfile profile,
      String reason,
      double voltageVolts,
      Load motors,
      boolean missingInputs) {}

  private final PowerIO io;
  private final PowerIOInputsAutoLogged inputs = new PowerIOInputsAutoLogged();
  private final DoubleSupplier clock;
  private final Supplier<PowerProfile> intent;
  private final List<Supplier<Load>> sources;
  private final PowerState state;

  private final Hold critical = new Hold(PowerConfig.LOW_VOLTAGE_SECONDS);
  private final Hold conserve = new Hold(PowerConfig.LOW_VOLTAGE_SECONDS);
  private final Hold overload = new Hold(PowerConfig.OVERLOAD_SECONDS);
  private final Hold recovery = new Hold(PowerConfig.RECOVERY_SECONDS);

  private PowerProfile protection = PowerProfile.NORMAL;
  private String reason = "NONE";
  private Load motors = new Load(0, 0, 0);
  private double voltage;
  private double lastTime = Double.NEGATIVE_INFINITY;

  private final Alert offline =
      new Alert(
          "Power",
          "Distribution offline",
          "Check PDH connection and controller voltage.",
          Alert.Level.MEDIUM);
  private final Alert limited =
      new Alert("Power", "Conserving power", "Check battery and current draw.", Alert.Level.MEDIUM);
  private final Alert severe =
      new Alert(
          "Power",
          "Critical power",
          "Check battery voltage and essential loads.",
          Alert.Level.HIGH);

  public PowerManager(
      PowerIO io,
      DoubleSupplier clock,
      PowerState state,
      Supplier<PowerProfile> intent,
      List<Supplier<Load>> sources) {
    this.io = io;
    this.clock = clock;
    this.state = state;
    this.intent = intent;
    this.sources = List.copyOf(sources);
  }

  public void readInputs() {
    motors = new Load(0, 0, 0);

    for (var source : sources) {
      motors = motors.plus(source.get());
    }

    io.updateInputs(inputs, motors.amps());
    Logger.processInputs("Power/Inputs", inputs);
    boolean useDistribution =
        inputs.connected && Double.isFinite(inputs.voltageVolts) && inputs.voltageVolts > 0;
    voltage = inputs.controllerVolts;

    if (useDistribution) {
      voltage = inputs.voltageVolts;
    }

    updateProtection(clock.getAsDouble());
    offline.set(!useDistribution);
    limited.set(protection == PowerProfile.CONSERVE);
    severe.set(protection == PowerProfile.CRITICAL);
  }

  public void publishState() {
    var requested = intent.get();
    var profile = protection;

    if (protection == PowerProfile.NORMAL) {
      profile = requested;
    }

    boolean missing = !motors.complete();
    state.accept(new Snapshot(requested, profile, reason, voltage, motors, missing));
  }

  private void updateProtection(double now) {
    // 时钟回退会打断连续计时，但不能凭此解除已经生效的保护。
    if (now < lastTime) {
      critical.reset();
      conserve.reset();
      overload.reset();
      recovery.reset();
    }

    lastTime = now;

    if (!Double.isFinite(voltage) || voltage <= 0) {
      critical.reset();
      enterCritical("NO_VOLTAGE");
      return;
    }

    // 两档低压分别连续计时，同时到期时危机档优先。
    if (critical.update(voltage < PowerConfig.CRITICAL_VOLTS, now)) {
      enterCritical("LOW_VOLTAGE");
      return;
    }

    if (protection != PowerProfile.NORMAL && meetsRecoveryThresholds()) {
      conserve.reset();
      overload.reset();

      if (recovery.update(true, now)) {
        recoverOneLevel(now);
      }
      return;
    }

    recovery.reset();

    if (protection != PowerProfile.CRITICAL) {
      updateConservation(now);
    }
  }

  private void enterCritical(String cause) {
    protection = PowerProfile.CRITICAL;
    reason = cause;
    recovery.reset();
    conserve.reset();
    overload.reset();
  }

  private boolean meetsRecoveryThresholds() {
    if (voltage <= PowerConfig.RECOVERY_VOLTS) {
      return false;
    }

    return motors.complete() && motors.amps() < PowerConfig.RECOVERY_AMPS;
  }

  private void recoverOneLevel(double now) {
    recovery.reset();

    if (protection == PowerProfile.CRITICAL) {
      protection = PowerProfile.CONSERVE;
      reason = "RECOVERING";

      // 本帧也是下一级连续健康的起点。
      recovery.update(true, now);
    } else {
      protection = PowerProfile.NORMAL;
      reason = "NONE";
    }
  }

  private void updateConservation(double now) {
    boolean lowVoltageSustained = conserve.update(voltage < PowerConfig.CONSERVE_VOLTS, now);
    boolean overloadActive = overload.update(motors.amps() > PowerConfig.OVERLOAD_AMPS, now);

    // 电流缺测时，已读到的总和可能偏低。直接进入节电档，恢复时也必须等所有电机数据齐全。
    if (!motors.complete()) {
      reason = "MISSING_CURRENT";
    } else if (overloadActive) {
      reason = "OVERLOAD";
    } else if (lowVoltageSustained) {
      reason = "WEAK_VOLTAGE";
    } else {
      return;
    }

    protection = PowerProfile.CONSERVE;
  }

  private static final class Hold {
    private final double seconds;
    private double start = Double.NaN;

    Hold(double seconds) {
      this.seconds = seconds;
    }

    boolean update(boolean active, double now) {
      if (!active) {
        reset();
        return false;
      }

      if (Double.isNaN(start) || now < start) {
        start = now;
      }

      return now >= start + seconds;
    }

    void reset() {
      start = Double.NaN;
    }
  }

  @Override
  public void close() {
    offline.close();
    limited.close();
    severe.close();
    io.close();
  }
}
