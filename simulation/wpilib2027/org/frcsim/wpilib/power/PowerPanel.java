// 一块 CTRE PDP 与模拟主控共用一条母线。按接线顺序读取真实设备的供电电流，末路留给常驻负载。
// 只对本机 HAL 写入，保存并恢复原读数。对手只需独立电池，不连接此面板。
package org.frcsim.wpilib.power;

import com.ctre.phoenix6.sim.TalonFXSimState;
import java.util.ArrayList;
import java.util.List;
import org.frcsim.power.PowerBus;
import org.frcsim.power.PowerBus.Device;
import org.frcsim.power.PowerBus.Snapshot;
import org.wpilib.simulation.PDPSim;
import org.wpilib.simulation.RoboRioSim;

public final class PowerPanel implements AutoCloseable {
  private record Circuit(TalonFXSimState motor, Device load) {}

  private final PowerBus bus;
  private final PDPSim pdp;
  private final List<Circuit> circuits = new ArrayList<>();
  private final double[] previousAmps = new double[16];
  private final double previousPdp;
  private final double previousRio;
  private boolean closed;

  public PowerPanel(int address, PowerBus bus) {
    this.bus = bus;
    pdp = new PDPSim(address);
    if (!pdp.getInitialized()) throw new IllegalStateException("未连接 PDP " + address);
    previousRio = RoboRioSim.getVInVoltage();
    previousPdp = pdp.getVoltage();
    for (int i = 0; i < previousAmps.length; i++) previousAmps[i] = pdp.getCurrent(i);
    for (int i = 0; i < previousAmps.length; i++) pdp.setCurrent(i, 0);
    supply(volts());
  }

  public void connect(String name, TalonFXSimState motor, double seconds) {
    if (circuits.size() >= previousAmps.length - 1
        || circuits.stream().anyMatch(c -> c.motor() == motor)) {
      throw new IllegalArgumentException("配电表接线重复或已满 " + name);
    }
    circuits.add(new Circuit(motor, bus.register(name, seconds)));
  }

  /** Phoenix 的模拟端接受下限为 4 V，模型的原始值保留在快照中。 */
  public double volts() {
    return Math.max(4, bus.volts());
  }

  /** 在本批设备已收到供电后读一次负载，结算上一时段并写下批电压。 */
  public Snapshot sample() {
    double supply = volts();
    for (var circuit : circuits) {
      var motor = circuit.motor();
      double amps = motor.getSupplyCurrent();
      circuit.load().publish(supply, amps, motor.getLastStatusCode().isOK());
    }
    return bus.sample();
  }

  /** 在主线程开始读输入前一次写出完整帧。避免读电压与读分路之间跨过一个设备周期。 */
  public void publish(Snapshot frame) {
    for (int i = 0; i < frame.devices().size(); i++)
      pdp.setCurrent(i, frame.devices().get(i).drawnAmps());
    supply(Math.max(4, frame.voltage().after()));
  }

  private void supply(double volts) {
    pdp.setVoltage(volts);
    RoboRioSim.setVInVoltage(volts);
  }

  @Override
  public void close() {
    if (closed) return;
    closed = true;
    for (int i = 0; i < previousAmps.length; i++) pdp.setCurrent(i, previousAmps[i]);
    pdp.setVoltage(previousPdp);
    RoboRioSim.setVInVoltage(previousRio);
  }
}
