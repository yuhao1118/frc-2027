// 本车所有 Phoenix 设备共用一个电池和配电表。物理线程只负责取电与结算。
// 机器人开始读输入前向 HAL 发布同一批电压和电流，不重复采样。
package combata.installation;

import ctre.PhoenixLoads;
import frc.robot.RobotContainer.SimHardware.Ports;
import org.frcsim.power.Battery;
import org.frcsim.power.Battery.Spec;
import org.frcsim.power.PowerBus;
import org.frcsim.power.PowerBus.Snapshot;
import org.wpilib.simulation.BatterySim;
import org.wpilib.system.Timer;
import wpilib.PowerPanel;

public final class OnboardPower implements AutoCloseable {
  public record Frame(Snapshot bus, Battery.State state) {
    public boolean clipped() {
      return bus.voltage().before() < 4 || bus.voltage().after() < 4;
    }

    public boolean exhausted() {
      return state != null && !state.usable();
    }

    public boolean valid() {
      return bus.complete() && !clipped() && !exhausted();
    }
  }

  private final PowerBus bus;
  private final PhoenixLoads loads;
  private final double initialCharge;
  private final PowerPanel panel;
  private final Battery battery;
  private final Spec spec;

  public OnboardPower(Ports ports, String model, String condition, double period) {
    var drive = ports.drive();
    var lift = ports.elevator();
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

      if (condition.equals("weak")) {
        resistance = .020;
      }

      spec = Spec.agm(resistance);

      if (condition.equals("partial")) {
        initialCharge = .5;
      } else {
        initialCharge = 1;
      }

      battery = new Battery(spec, initialCharge);
      bus = new PowerBus(Timer::getMonotonicTimestamp, PowerBus.dynamic(battery), auxiliary);
    }

    loads = new PhoenixLoads(bus, PowerPanel.CHANNELS - 1);
    panel = new PowerPanel(ports.pdpAddress(), volts());

    try {
      for (int i = 0; i < 4; i++) {
        loads.connect("Drive" + i, drive.modules().get(i).drive(), period);
      }

      for (int i = 0; i < 4; i++) {
        loads.connect("Steer" + i, drive.modules().get(i).steer(), period);
      }

      loads.connect("Elevator0", lift.leader(), period);
      loads.connect("Elevator1", lift.follower(), period);
      if (ports.tools() != null) {
        var arm = ports.tools().arm();
        var intake = ports.tools().intake();
        loads.connect("ArmPivot", arm.pivot(), period);
        loads.connect("ArmRoller", arm.roller(), period);
        loads.connect("IntakePivot", intake.pivot(), period);
        loads.connect("IntakeRoller", intake.roller(), period);
        loads.connect("IntakeCentering", intake.centering(), period);
      }
    } catch (RuntimeException | Error failure) {
      close();
      throw failure;
    }
  }

  public double volts() {
    return deviceVoltage(bus.volts());
  }

  // Phoenix 的设备电压下限为 4 V，快照始终保留电池模型原值。
  private static double deviceVoltage(double raw) {
    return Math.max(4, raw);
  }

  public Frame sample() {
    loads.read(volts());
    var load = bus.sample();

    if (battery == null) {
      return new Frame(load, null);
    }

    return new Frame(load, battery.state());
  }

  public void publish(Frame last) {
    var sample = last.bus();
    panel.publish(sample, deviceVoltage(sample.voltage().after()));
  }

  public Spec spec() {
    return spec;
  }

  public double initialCharge() {
    return initialCharge;
  }

  @Override
  public void close() {
    panel.close();
  }
}
