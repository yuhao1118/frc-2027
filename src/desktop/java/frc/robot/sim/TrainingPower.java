// 本车桌面供电。收取各机构 SimState 的实际负载，一周期只算一次母线，最后恢复进程电压。
// 上报的电机保护信号仍走原 IO，掉线不影响这里独立统计的物理负载。
package frc.robot.sim;

import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import frc.robot.subsystems.power.PowerIO;
import java.util.List;
import org.frcsim.power.Battery;
import org.frcsim.power.Battery.Spec;
import org.frcsim.power.PowerBus;
import org.frcsim.power.PowerBus.Reading;
import org.frcsim.power.PowerBus.Snapshot;
import org.frcsim.wpilib.PhoenixSwerve;
import org.frcsim.wpilib.power.PhoenixLoads;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

final class TrainingPower implements PowerIO {
  private static final String KEY = "Simulation/Battery/";
  private final PowerBus bus;
  private final Battery battery;
  private final Spec spec;
  private final PhoenixLoads drive;
  private final PhoenixLoads steer;
  private final PhoenixLoads lift;
  private final double initialCharge;
  private double original;
  private boolean connected;
  private boolean active;
  private boolean validRun;

  TrainingPower(String model, String condition, double auxiliary) {
    if (model.equals("wpilib")) {
      spec = null;
      battery = null;
      initialCharge = -1;
      bus =
          new PowerBus(
              Timer::getMonotonicTimestamp,
              PowerBus.instantaneous(BatterySim::calculateDefaultBatteryLoadedVoltage),
              auxiliary);
    } else {
      double resistance = .015;
      if (condition.equals("weak")) resistance = .020;
      spec = Spec.agm(resistance);
      if (condition.equals("partial")) initialCharge = .5;
      else initialCharge = 1;
      battery = new Battery(spec, initialCharge);
      bus = new PowerBus(Timer::getMonotonicTimestamp, PowerBus.dynamic(battery), auxiliary);
    }
    drive = new PhoenixLoads(bus, "Drive", 4, .005);
    steer = new PhoenixLoads(bus, "Steer", 4, .005);
    lift = new PhoenixLoads(bus, "Elevator", 2, Constants.LOOP_PERIOD_SECONDS);
  }

  // 仅由 SIM 装配入口调用。底盘 Notifier 启动前就要有正确的静置供电。
  void connect() {
    if (connected) throw new IllegalStateException("重复接入模拟电源");
    original = RoboRioSim.getVInVoltage();
    connected = true;
    try {
      RoboRioSim.setVInVoltage(Math.max(4, bus.volts()));
      if (spec != null) {
        Logger.recordOutput(KEY + "CapacityAh", spec.capacityAh());
        Logger.recordOutput(KEY + "SeriesOhms", spec.seriesOhms());
        Logger.recordOutput(KEY + "PolarizationOhms", spec.polarizationOhms());
        Logger.recordOutput(KEY + "RecoverySeconds", spec.recoverySeconds());
        Logger.recordOutput(KEY + "InitialCharge", initialCharge);
      }
      Logger.recordOutput(KEY + "InitialVolts", RobotController.getBatteryVoltage());
    } catch (RuntimeException | Error failure) {
      close();
      throw failure;
    }
  }

  void monitor(PhoenixSwerve bridge) {
    bridge.monitor(drive, steer);
  }

  void elevator(double volts, TalonFXSimState leader, TalonFXSimState follower) {
    lift.read(0, leader, volts);
    lift.read(1, follower, volts);
  }

  @Override
  public void updateInputs(PowerIOInputs inputs, double motorAmps) {
    if (!connected) throw new IllegalStateException("模拟母线未接入");
    var sample = bus.sample();
    double raw = sample.voltage().after();
    // 本版 TalonFX 对低于 4 V 的供电作下限处理。整个世界同值并单独标出无效段。
    double delivered = Math.max(4, raw);
    RoboRioSim.setVInVoltage(delivered);
    double writtenAt = Timer.getMonotonicTimestamp();
    inputs.version = 1;
    inputs.present = true;
    inputs.connected = true;
    inputs.totalCurrentAmps = sample.amps();
    inputs.voltageVolts = RoboRioSim.getVInVoltage();
    inputs.controllerVolts = RobotController.getBatteryVoltage();
    Logger.recordOutput(KEY + "WrittenAt", writtenAt);
    Logger.recordOutput(KEY + "ControllerVolts", inputs.controllerVolts);
    Logger.recordOutput(KEY + "BusVolts", inputs.voltageVolts);
    Logger.recordOutput(KEY + "ProtectionAmps", motorAmps);
    record(sample);
  }

  private void record(Snapshot sample) {
    var supply = sample.voltage();
    boolean clipped = supply.after() < 4 || supply.before() < 4;
    boolean exhausted = battery != null && !battery.state().usable();
    Logger.recordOutput(KEY + "Time", sample.time());
    Logger.recordOutput(KEY + "Duration", sample.seconds());
    Logger.recordOutput(KEY + "Complete", sample.complete());
    Logger.recordOutput(KEY + "Clipped", clipped);
    Logger.recordOutput(KEY + "OutOfRange", exhausted);
    boolean valid = sample.complete() && !clipped && !exhausted;
    // 单帧恢复后仍保留本次练习的缺测记录，避免拿最后一帧的绿灯给整趟计分。
    boolean enabled = RobotState.isEnabled();
    if (enabled && !active) validRun = true;
    if (enabled && !valid) validRun = false;
    active = enabled;
    Logger.recordOutput(KEY + "Valid", valid);
    Logger.recordOutput(KEY + "RunValid", validRun);
    Logger.recordOutput(KEY + "BeforeVolts", supply.before());
    Logger.recordOutput(KEY + "RawVolts", supply.after());
    Logger.recordOutput(KEY + "TotalAmps", sample.amps());
    Logger.recordOutput(KEY + "AmpHours", sample.ampHours());
    Logger.recordOutput(KEY + "WattHours", sample.wattHours());
    if (battery != null) {
      var state = battery.state();
      Logger.recordOutput(KEY + "Charge", state.charge());
      Logger.recordOutput(KEY + "OpenCircuitVolts", state.openCircuitVolts());
      Logger.recordOutput(KEY + "SeriesDropVolts", state.amps() * spec.seriesOhms());
      Logger.recordOutput(KEY + "SlowDropVolts", state.slowDropVolts());
    }
    recordDevices(sample.devices());
  }

  private static void recordDevices(List<Reading> devices) {
    int n = devices.size();
    var names = new String[n];
    var signed = new double[n];
    var drawn = new double[n];
    var valid = new boolean[n];
    var age = new double[n];
    var voltage = new double[n];
    var deliveredAt = new double[n];
    var ah = new double[n];
    var wh = new double[n];
    for (int i = 0; i < n; i++) {
      var r = devices.get(i);
      names[i] = r.name();
      signed[i] = r.signedAmps();
      drawn[i] = r.drawnAmps();
      valid[i] = r.valid();
      age[i] = r.ageSeconds();
      voltage[i] = r.deliveredVolts();
      deliveredAt[i] = r.deliveredAt();
      ah[i] = r.ampHours();
      wh[i] = r.wattHours();
    }
    Logger.recordOutput(KEY + "Devices", names);
    Logger.recordOutput(KEY + "SignedAmps", signed);
    Logger.recordOutput(KEY + "DrawnAmps", drawn);
    Logger.recordOutput(KEY + "Fresh", valid);
    Logger.recordOutput(KEY + "AgeSeconds", age);
    Logger.recordOutput(KEY + "DeliveredVolts", voltage);
    Logger.recordOutput(KEY + "DeliveredAt", deliveredAt);
    Logger.recordOutput(KEY + "DeviceAh", ah);
    Logger.recordOutput(KEY + "DeviceWh", wh);
    Logger.recordOutput(KEY + "DriveAmps", drawn[0] + drawn[1] + drawn[2] + drawn[3]);
    Logger.recordOutput(KEY + "SteerAmps", drawn[4] + drawn[5] + drawn[6] + drawn[7]);
    Logger.recordOutput(KEY + "ElevatorAmps", drawn[8] + drawn[9]);
    Logger.recordOutput(KEY + "AuxiliaryAmps", drawn[10]);
  }

  @Override
  public void close() {
    if (!connected) return;
    RoboRioSim.setVInVoltage(original);
    connected = false;
  }
}
