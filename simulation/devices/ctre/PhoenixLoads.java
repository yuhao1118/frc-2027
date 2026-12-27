// 每个 Phoenix 模拟端只接一次。供电电流与最近一次读取状态配对提交给母线。
// 同一批先交付所有支路，母线由本车接线层统一结算。
package ctre;

import com.ctre.phoenix6.sim.TalonFXSimState;
import java.util.ArrayList;
import java.util.List;
import org.frcsim.power.PowerBus;
import org.frcsim.power.PowerBus.Device;

public final class PhoenixLoads {
  private record Circuit(TalonFXSimState motor, Device load) {}

  private final List<Circuit> circuits = new ArrayList<>();
  private final PowerBus bus;
  private final int capacity;

  public PhoenixLoads(PowerBus bus, int capacity) {
    this.bus = bus;
    this.capacity = capacity;
  }

  public void connect(String name, TalonFXSimState motor, double seconds) {
    if (circuits.size() >= capacity || circuits.stream().anyMatch(c -> c.motor() == motor)) {
      throw new IllegalArgumentException("配电表接线重复或已满 " + name);
    }

    circuits.add(new Circuit(motor, bus.register(name, seconds)));
  }

  public void read(double supply) {
    for (var circuit : circuits) {
      var motor = circuit.motor();
      double amps = motor.getSupplyCurrent();

      circuit.load().publish(supply, amps, motor.getLastStatusCode().isOK());
    }
  }
}
