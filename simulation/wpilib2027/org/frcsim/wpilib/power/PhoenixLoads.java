// 一组电机在同一设备更新点采样。每个 SimState 只有本机构的 IO 读取。
// 供电电流由 Phoenix 计算。读取后立即取状态，避免被后续模拟调用覆盖。
package org.frcsim.wpilib.power;

import com.ctre.phoenix6.sim.TalonFXSimState;
import org.frcsim.power.PowerBus;
import org.frcsim.power.PowerBus.Device;

public final class PhoenixLoads {
  private final Device[] ports;

  public PhoenixLoads(PowerBus bus, String name, int count, double period) {
    ports = new Device[count];
    for (int i = 0; i < count; i++) ports[i] = bus.register(name + i, period);
  }

  public void read(int index, TalonFXSimState motor, double volts) {
    double amps = motor.getSupplyCurrent();
    ports[index].publish(volts, amps, motor.getLastStatusCode().isOK());
  }
}
