// 一台 TalonFX 的电气信号和供电上限，电机本身仍由机构 IO 创建和关闭。
// IO 负责同总线批量刷新，随后从这里读取电流、设备复位和限流确认。
package frc.robot.lib.hardware.ctre;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.Arrays;
import java.util.OptionalDouble;
import java.util.function.BooleanSupplier;
import org.wpilib.driverstation.RobotState;

public final class TalonFXPower implements AutoCloseable {
  /** 由机构的 @AutoLog 输入继承，数组顺序由机构定义。 */
  public static class Inputs {
    public double[] supplyCurrentAmps;
    public double[] supplyAgeSeconds;
    public boolean[] supplyValid;
    public String[] supplyStatus;
    public double[] limitTargetAmps;
    public double[] limitConfirmedAmps;
    public long[] limitGeneration;
    public double[] limitDurationMs;
    public String[] limitStatus;

    protected Inputs(int count) {
      supplyCurrentAmps = new double[count];
      supplyAgeSeconds = new double[count];
      supplyValid = new boolean[count];
      supplyStatus = new String[count];
      limitTargetAmps = new double[count];
      limitConfirmedAmps = new double[count];
      limitGeneration = new long[count];
      limitDurationMs = new double[count];
      limitStatus = new String[count];
      Arrays.fill(supplyStatus, "MISSING");
      Arrays.fill(limitStatus, "MISSING");
      Arrays.fill(limitTargetAmps, Double.NaN);
      Arrays.fill(limitConfirmedAmps, Double.NaN);
    }
  }

  private static final double SUPPLY_HZ = 50;
  private static final double MAX_AGE_SECONDS = 0.1;
  public final BaseStatusSignal voltage;
  public final BaseStatusSignal stator;
  public final BaseStatusSignal supply;
  private final TalonFX motor;
  private final BooleanSupplier reset;
  private final StatusCode frequency;
  private double appliedHz;
  private TalonFXLimitWriter.Limit limit;
  private boolean sampled;
  private boolean connected;
  private boolean rebooted;

  public TalonFXPower(TalonFX motor) {
    this.motor = motor;
    reset = motor.getResetOccurredChecker();
    voltage = motor.getMotorVoltage(false);
    stator = motor.getStatorCurrent(false);
    supply = motor.getSupplyCurrent(false);
    frequency = supply.setUpdateFrequency(SUPPLY_HZ);
  }

  /** 设备配置和总线优化完成后，核对实际发布频率并读回整组限流基线。 */
  public void finishSetup(TalonFXLimitWriter writer) {
    appliedHz = supply.getAppliedUpdateFrequency();
    limit = writer.bind(motor);
  }

  public void readInputs(Inputs inputs, int index) {
    connected = motor.isConnected();
    boolean resetOccurred = reset.getAsBoolean();
    rebooted = sampled && resetOccurred;
    sampled = true;
    var timestamp = supply.getTimestamp();
    double age = timestamp.getLatency();
    double amps = supply.getValueAsDouble();
    String status =
        validate(
            connected, frequency, appliedHz, supply.getStatus(), timestamp.isValid(), age, amps);
    inputs.supplyCurrentAmps[index] = amps;
    inputs.supplyAgeSeconds[index] = age;
    inputs.supplyValid[index] = status.equals("OK");
    inputs.supplyStatus[index] = status;
    limit.readInputs(inputs, index, connected, rebooted, RobotState.isDisabled());
  }

  public boolean connected() {
    return connected;
  }

  public boolean rebooted() {
    return rebooted;
  }

  public void setSupplyLimit(OptionalDouble cap) {
    limit.request(cap);
  }

  @Override
  public void close() {
    limit.close();
  }

  static String validate(
      boolean connected,
      StatusCode frequency,
      double appliedHz,
      StatusCode status,
      boolean hasTime,
      double age,
      double amps) {
    if (!connected) return "DISCONNECTED";
    if (!frequency.isOK()) return frequency.name();
    if (!(appliedHz >= SUPPLY_HZ)) return "LOW_FREQUENCY";
    if (!status.isOK()) return status.name();
    if (!hasTime || !Double.isFinite(age) || age < 0 || age > MAX_AGE_SECONDS) return "STALE";
    if (!Double.isFinite(amps)) return "INVALID_CURRENT";
    return "OK";
  }
}
