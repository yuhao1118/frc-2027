// 用本年度 WPILib 核对可调电池的静态极限。动态和容量试验只依赖纯 Java 库。
// 无 HAL 全局写入，测试目标为两种独立算法在同一组输入下的一致性。
package frc.sim.combata;

import static org.junit.jupiter.api.Assertions.*;

import org.frcsim.power.Battery;
import org.frcsim.power.Battery.Spec;
import org.junit.jupiter.api.Test;
import org.wpilib.simulation.BatterySim;

class BatterySimTest {
  @Test
  void theResistiveLimitMatchesBatterySim() {
    var battery = new Battery(new Spec(18, .020, 0, 1, z -> 12), 1);
    for (double amps : new double[] {0, 1, 10, 50, 90, 150, 240, 300, 0}) {
      var loaded = battery.advance(.01, amps);
      assertEquals(BatterySim.calculateDefaultBatteryLoadedVoltage(amps), loaded.volts(), 1e-10);
    }
  }
}
