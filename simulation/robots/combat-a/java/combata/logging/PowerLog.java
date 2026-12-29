// 按主线程取得的完整供电批次记录电池、分路电流与累计能量。
// 只追踪本次运行的样本有效性，不读取电机或改变供电。
package combata.logging;

import combata.installation.OnboardPower.Frame;
import java.util.List;
import org.frcsim.power.Battery.Spec;
import org.frcsim.power.PowerBus.Reading;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

public final class PowerLog {
  private static final String KEY = "Simulation/Battery/";

  private final Spec spec;
  private boolean active;
  private boolean validRun;

  public PowerLog(Spec spec, double initialCharge) {
    this.spec = spec;

    if (spec != null) {
      Logger.recordOutput(KEY + "CapacityAh", spec.capacityAh());
      Logger.recordOutput(KEY + "SeriesOhms", spec.seriesOhms());
      Logger.recordOutput(KEY + "PolarizationOhms", spec.polarizationOhms());
      Logger.recordOutput(KEY + "RecoverySeconds", spec.recoverySeconds());
      Logger.recordOutput(KEY + "InitialCharge", initialCharge);
    }

    Logger.recordOutput(KEY + "InitialVolts", RobotController.getBatteryVoltage());
  }

  public void record(Frame last, List<Frame> frames) {
    var sample = last.bus();
    Logger.recordOutput(KEY + "WrittenAt", Timer.getMonotonicTimestamp());
    Logger.recordOutput(KEY + "BusVolts", RoboRioSim.getVInVoltage());
    Logger.recordOutput(KEY + "ControllerVolts", RobotController.getBatteryVoltage());

    // 每次设备结算都留下区间数据，即使两个连续的主循环之间结算了多次也能复算 Ah 和 Wh。
    var times = frames.stream().mapToDouble(f -> f.bus().time()).toArray();
    var amps = frames.stream().mapToDouble(f -> f.bus().amps()).toArray();
    var before = frames.stream().mapToDouble(f -> f.bus().voltage().before()).toArray();
    var after = frames.stream().mapToDouble(f -> f.bus().voltage().after()).toArray();
    Logger.recordOutput(KEY + "SampleTimes", times);
    Logger.recordOutput(KEY + "SampleAmps", amps);
    Logger.recordOutput(KEY + "SampleBeforeVolts", before);
    Logger.recordOutput(KEY + "SampleVolts", after);
    var supply = sample.voltage();
    boolean valid = last.valid() && frames.stream().allMatch(Frame::valid);

    Logger.recordOutput(KEY + "Time", sample.time());
    Logger.recordOutput(KEY + "Duration", sample.seconds());
    Logger.recordOutput(KEY + "Complete", sample.complete());
    Logger.recordOutput(KEY + "Clipped", last.clipped());
    Logger.recordOutput(KEY + "OutOfRange", last.exhausted());

    // 开启期间任一批缺测都应保留，不能只看主线程读到的最后一批。
    boolean enabled = RobotState.isEnabled();

    if (enabled && !active) {
      validRun = true;
    }

    if (enabled && !valid) {
      validRun = false;
    }

    active = enabled;
    Logger.recordOutput(KEY + "Valid", valid);
    Logger.recordOutput(KEY + "RunValid", validRun);
    Logger.recordOutput(KEY + "BeforeVolts", supply.before());
    Logger.recordOutput(KEY + "RawVolts", supply.after());
    Logger.recordOutput(KEY + "TotalAmps", sample.amps());
    Logger.recordOutput(KEY + "AmpHours", sample.ampHours());
    Logger.recordOutput(KEY + "WattHours", sample.wattHours());

    if (last.state() != null) {
      var state = last.state();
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
    if (n == 16) {
      Logger.recordOutput(KEY + "ArmAmps", drawn[10] + drawn[11]);
      Logger.recordOutput(KEY + "IntakeAmps", drawn[12] + drawn[13] + drawn[14]);
    }
    Logger.recordOutput(KEY + "AuxiliaryAmps", drawn[n - 1]);
  }
}
