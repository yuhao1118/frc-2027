// 调度前读取配电输入，按连续异常时长降级，逐级恢复。
// 底盘是当前唯一参与预算的负载，比例通过 PowerState 发布。
package frc.robot.subsystems.power;

import frc.robot.robotstate.PowerState;
import frc.robot.robotstate.PowerState.Level;
import frc.robot.subsystems.power.PowerAllocator.Priority;
import frc.robot.subsystems.power.PowerAllocator.Request;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.util.Alert;

public final class PowerManager implements AutoCloseable {
  private final PowerIO io;
  private final PowerIOInputsAutoLogged inputs = new PowerIOInputsAutoLogged();
  private final DoubleSupplier clock;
  private final DoubleSupplier demand;
  private final PowerState state;
  private final Hold critical = new Hold(0.3);
  private final Hold conserve = new Hold(0.5);
  private final Hold overload = new Hold(1);
  private final Hold recovery = new Hold(2);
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

  public PowerManager(PowerIO io, DoubleSupplier clock, DoubleSupplier demand, PowerState state) {
    this.io = io;
    this.clock = clock;
    this.demand = demand;
    this.state = state;
  }

  public void update() {
    io.updateInputs(inputs);
    Logger.processInputs("Power/Inputs", inputs);
    double voltage = inputs.controllerVolts;
    if (inputs.connected) voltage = inputs.voltageVolts;
    Level level = Level.NORMAL;
    if (inputs.present) level = evaluate(voltage, clock.getAsDouble());
    double budget =
        PowerConfig.BUDGET_AMPS
            * switch (level) {
              case NORMAL -> 1.0;
              case CONSERVE -> 0.6;
              case CRITICAL -> 0.35;
            };
    double requested = demand.getAsDouble();
    var allocation =
        PowerAllocator.allocate(
            budget, new Request(Priority.ESSENTIAL, requested, PowerConfig.FLOOR_AMPS));
    state.accept(level, allocation.scale(0, requested));
    offline.set(inputs.present && !inputs.connected);
    limited.set(level == Level.CONSERVE);
    severe.set(level == Level.CRITICAL || allocation.shortfall());
    Logger.recordOutput("Power/MissingInputs", !inputs.present);
    Logger.recordOutput("Power/EffectiveVoltageVolts", voltage);
    Logger.recordOutput("Power/BudgetAmps", budget);
    Logger.recordOutput("Power/Drive/RequestedAmps", requested);
    Logger.recordOutput("Power/Drive/GrantedAmps", allocation.granted()[0]);
    Logger.recordOutput("Power/FloorShortfall", allocation.shortfall());
  }

  private Level evaluate(double voltage, double now) {
    boolean low = critical.update(voltage < 10.2, now);
    boolean weak = conserve.update(voltage < 11, now);
    boolean high =
        overload.update(
            inputs.connected && inputs.totalCurrentAmps > PowerConfig.BUDGET_AMPS * 1.1, now);
    boolean healthy =
        Double.isFinite(voltage)
            && voltage > 11.6
            && (!inputs.connected || inputs.totalCurrentAmps < PowerConfig.BUDGET_AMPS);
    boolean recovered = recovery.update(state.level() != Level.NORMAL && healthy, now);
    if (!Double.isFinite(voltage) || voltage <= 0 || low) return Level.CRITICAL;
    if (recovered) {
      recovery.reset();
      if (state.level() == Level.CRITICAL) return Level.CONSERVE;
      return Level.NORMAL;
    }
    if (state.level() == Level.NORMAL && (weak || high)) return Level.CONSERVE;
    return state.level();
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
      if (Double.isNaN(start) || now < start) start = now;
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
