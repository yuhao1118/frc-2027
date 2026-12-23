// 全车 Phoenix 设备共用一个电池和配电表。物理线程只负责取电与结算。
// 机器人开始读输入前向 HAL 发布同一批电压和电流，随后写出诊断数据。
package frc.sim.combata;

import frc.robot.RobotContainer.SimHardware.Ports;
import java.util.List;
import org.frcsim.power.Battery;
import org.frcsim.power.Battery.Spec;
import org.frcsim.power.PowerBus;
import org.frcsim.power.PowerBus.Reading;
import org.frcsim.power.PowerBus.Snapshot;
import org.frcsim.wpilib.power.PowerPanel;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

final class VehiclePower implements AutoCloseable {
  record Frame(Snapshot bus, Battery.State state) {
    boolean clipped() {
      return bus.voltage().before() < 4 || bus.voltage().after() < 4;
    }

    boolean exhausted() {
      return state != null && !state.usable();
    }

    boolean valid() {
      return bus.complete() && !clipped() && !exhausted();
    }
  }

  private static final String KEY = "Simulation/Battery/";
  private final PowerPanel panel;
  private final Battery battery;
  private final Spec spec;
  private boolean active;
  private boolean validRun;

  VehiclePower(int address, String model, String condition, Ports ports) {
    var drive = ports.drive();
    var lift = ports.elevator();
    PowerBus bus;
    double initialCharge;
    double auxiliary = 5;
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
    panel = new PowerPanel(address, bus);
    try {
      for (int i = 0; i < 4; i++)
        panel.connect("Drive" + i, drive.modules().get(i).drive(), PhysicsLoop.PERIOD);
      for (int i = 0; i < 4; i++)
        panel.connect("Steer" + i, drive.modules().get(i).steer(), PhysicsLoop.PERIOD);
      panel.connect("Elevator0", lift.leader(), PhysicsLoop.PERIOD);
      panel.connect("Elevator1", lift.follower(), PhysicsLoop.PERIOD);
      if (ports.tools() != null) {
        var arm = ports.tools().arm();
        var intake = ports.tools().intake();
        panel.connect("ArmPivot", arm.pivot(), PhysicsLoop.PERIOD);
        panel.connect("ArmRoller", arm.roller(), PhysicsLoop.PERIOD);
        panel.connect("IntakePivot", intake.pivot(), PhysicsLoop.PERIOD);
        panel.connect("IntakeRoller", intake.roller(), PhysicsLoop.PERIOD);
        panel.connect("IntakeCentering", intake.centering(), PhysicsLoop.PERIOD);
      }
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

  double volts() {
    return panel.volts();
  }

  Frame sample() {
    var load = panel.sample();
    if (battery == null) return new Frame(load, null);
    return new Frame(load, battery.state());
  }

  void publish(Frame last, List<Frame> frames) {
    var sample = last.bus();
    panel.publish(sample);
    Logger.recordOutput(KEY + "WrittenAt", Timer.getMonotonicTimestamp());
    Logger.recordOutput(KEY + "BusVolts", RoboRioSim.getVInVoltage());
    Logger.recordOutput(KEY + "ControllerVolts", RobotController.getBatteryVoltage());
    // 每次设备结算都留下区间数据，即使两个连续的主循环之间结算了多次也能复算 Ah 和 Wh。
    Logger.recordOutput(
        KEY + "SampleTimes", frames.stream().mapToDouble(f -> f.bus().time()).toArray());
    Logger.recordOutput(
        KEY + "SampleAmps", frames.stream().mapToDouble(f -> f.bus().amps()).toArray());
    Logger.recordOutput(
        KEY + "SampleBeforeVolts",
        frames.stream().mapToDouble(f -> f.bus().voltage().before()).toArray());
    Logger.recordOutput(
        KEY + "SampleVolts", frames.stream().mapToDouble(f -> f.bus().voltage().after()).toArray());
    var supply = sample.voltage();
    boolean valid = last.valid() && frames.stream().allMatch(Frame::valid);
    Logger.recordOutput(KEY + "Time", sample.time());
    Logger.recordOutput(KEY + "Duration", sample.seconds());
    Logger.recordOutput(KEY + "Complete", sample.complete());
    Logger.recordOutput(KEY + "Clipped", last.clipped());
    Logger.recordOutput(KEY + "OutOfRange", last.exhausted());
    // 开启期间任一批缺测都应保留，不能只看主线程读到的最后一批。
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

  @Override
  public void close() {
    panel.close();
  }
}
