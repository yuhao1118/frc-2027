// 用可手算的恒流脉冲、错峰任务和 150 秒负载查电量与端电压。
// 同一电流序列分别冻结开路电压和慢压降，区分放电、恢复与瞬时内阻。
package org.frcsim.power;

import static org.junit.jupiter.api.Assertions.*;

import org.frcsim.power.Battery.Spec;
import org.frcsim.power.Battery.State;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class BatteryTest {
  private static final Spec NOMINAL = Spec.agm(.015);

  @Test
  void stepLoadAndRecovery() {
    var battery = new Battery(new Spec(18, .015, .005, 1, z -> 12.8), 1);
    assertEquals(11.3, battery.advance(0, 100).volts(), 1e-12);
    var off = battery.advance(1, 0);
    assertEquals(10.98394, off.beforeVolts(), 1e-5);
    assertEquals(12.48394, off.volts(), 1e-5);
    assertEquals(.99845679, off.charge(), 1e-8);
    assertEquals(100. / 3600, off.ampHours(), 1e-10);
    assertEquals(100. * (11.3 + 10.98394) / 7200, off.wattHours(), 1e-6);
    var again = battery.advance(1, 100);
    assertEquals(12.68373, again.beforeVolts(), 1e-5);
    assertTrue(again.volts() < 11.3);
    assertEquals(off.ampHours(), again.ampHours());
    assertEquals(off.charge(), again.charge());
  }

  @Test
  void chargeChangesTheTerminalVoltage() {
    var battery = new Battery(NOMINAL, 1);
    battery.advance(0, 100);
    var off = battery.advance(1, 0);
    double drop = .8 * 100 / (3600 * 18);
    assertEquals(10.98394 - drop, off.beforeVolts(), 1e-5);
    assertEquals(12.48394 - drop, off.volts(), 1e-5);
    assertEquals(12.68373 - drop, battery.advance(1, 0).volts(), 1e-5);

    double[] expected = {11.8, 11.9, 12, 12.15, 12.3, 12.45, 12.6, 12.7, 12.8};
    for (int i = 0; i < expected.length; i++)
      assertEquals(expected[i], new Battery(NOMINAL, i / 8.).state().volts(), 1e-12);
  }

  @Test
  void purelyResistiveSourceHasNoMemoryOfPriorPulses() {
    var battery = new Battery(new Spec(18, .020, 0, 1, z -> 12), 1);
    for (double current : new double[] {0, 50, 100, 150, 10, 150, 0}) {
      var state = battery.advance(.10, current);
      assertEquals(12 - .020 * current, state.volts(), 1e-12);
      assertEquals(0, state.slowDropVolts());
    }
    assertTrue(battery.state().charge() < 1);
  }

  @Test
  void staggeringReducesPeakWithoutReducingChargeDrawn() {
    double[] together = {160, 100, 0};
    double[] stagger = {100, 100, 60};
    var both = task(together);
    var later = task(stagger);
    assertEquals(10.08424, both.minVolts(), 1e-5);
    assertEquals(10.98271, later.minVolts(), 1e-5);
    assertTrue(both.criticalSeconds() > 0);
    assertEquals(0, later.criticalSeconds());
    assertTrue(later.lowSeconds() > 0 && later.lowSeconds() < .5);
    for (var run : new Run[] {both, later}) assertEquals(130, run.end().ampHours() * 3600, 1e-8);
  }

  private record Run(State end, double minVolts, double lowSeconds, double criticalSeconds) {}

  private static Run task(double[] halfSeconds) {
    var battery = new Battery(NOMINAL, 1);
    double low = 0, critical = 0, min = Double.POSITIVE_INFINITY;
    for (double amps : halfSeconds) {
      battery.advance(0, amps);
      for (int i = 0; i < 50; i++) {
        var step = battery.advance(.01, amps);
        min = Math.min(min, step.volts());
        if (step.volts() < 11) low += .01;
        if (step.volts() < 10.2) critical += .01;
      }
    }
    System.out.printf("固定任务 %.5f V，低于 11 V %.2f s，低于 10.2 V %.2f s%n", min, low, critical);
    return new Run(battery.state(), min, low, critical);
  }

  @ParameterizedTest
  @ValueSource(doubles = {.01, .005, .0025})
  void repeatedLoadsDistinguishSlowDropFromDischarge(double dt) {
    var battery = new Battery(NOMINAL, 1);
    var fixed = new Battery(new Spec(18, .015, .005, 1, z -> 12.8), 1);
    var staticSource = new Battery(new Spec(18, .015, 0, 1, z -> 12.8), 1);
    double first = 0, last = 0, low = 0;
    double firstFixed = 0;
    int ticks = (int) Math.round(1 / dt);
    for (int cycle = 0; cycle < 30; cycle++) {
      for (int i = 0; i < 5 * ticks; i++) {
        double current = 10;
        if (i < ticks) current = 120;
        else if (i < 2 * ticks) current = 60;
        // 切换瞬间不经过时间，再推进本步。
        battery.advance(0, current);
        fixed.advance(0, current);
        staticSource.advance(0, current);
        var measured = battery.advance(dt, current);
        var dynamic = fixed.advance(dt, current);
        var resistive = staticSource.advance(dt, current);
        if (measured.volts() < 11) low += dt;
        assertEquals(12.8 - .015 * current, resistive.volts(), 1e-10);
        assertEquals(dynamic.slowDropVolts(), measured.slowDropVolts(), 1e-10);
        assertEquals(12.8 - measured.openCircuitVolts(), dynamic.volts() - measured.volts(), 1e-10);
        if (i == ticks - 1) {
          if (cycle == 0) {
            first = measured.volts();
            firstFixed = dynamic.volts();
          }
          last = measured.volts();
          if (cycle > 0) assertTrue(dynamic.volts() < firstFixed);
        }
      }
    }
    var end = battery.state();
    assertEquals(1.75, end.ampHours(), 1e-9);
    assertEquals(1 - 1.75 / 18, end.charge(), 1e-9);
    // 每个周期的 p_next = p * exp(-5) + base，30 组的闭式和。
    double base =
        .6 * (1 - Math.exp(-1)) * Math.exp(-4)
            + .3 * (1 - Math.exp(-1)) * Math.exp(-3)
            + .05 * (1 - Math.exp(-3));
    double slow = base * (1 - Math.exp(-150)) / (1 - Math.exp(-5));
    assertEquals(slow, end.slowDropVolts(), 1e-10);
    assertEquals(12.8 - .8 * 1.75 / 18 - .15 - slow, end.volts(), 1e-9);
    assertEquals(30, low, 1e-7);
    assertTrue(first - last > .07);
    System.out.printf(
        "150 s 步长 %.4f 首末脉冲 %.6f / %.6f V 末态 %.6f V 低压 %.2f s %.5f Ah %.5f Wh%n",
        dt, first, last, end.volts(), low, end.ampHours(), end.wattHours());
  }

  @Test
  void twoBatteriesAndAnExhaustedCell() {
    var own = new Battery(NOMINAL, 1);
    var other = new Battery(Spec.agm(.020), .5);
    own.advance(0, 100);
    assertEquals(10.3, other.advance(0, 100).volts(), 1e-10);
    assertEquals(11.3, own.state().volts(), 1e-10);
    assertFalse(other.advance(360, 0).usable());
    assertEquals(0, other.state().charge());
    assertEquals(1, own.state().charge());
    var overload = own.advance(0, 1000);
    assertFalse(overload.usable());
    assertTrue(overload.volts() < 0);
    assertFalse(own.advance(.01, 0).usable());
  }

  @Test
  void invalidParametersOrInputCannotPoisonTheState() {
    var cell = new Battery(NOMINAL, 1);
    var initial = cell.state();
    for (double bad : new double[] {-1, Double.NaN, Double.POSITIVE_INFINITY}) {
      assertThrows(IllegalArgumentException.class, () -> new Battery(NOMINAL, bad));
      assertThrows(IllegalArgumentException.class, () -> cell.advance(bad, 0));
      assertThrows(IllegalArgumentException.class, () -> cell.advance(.1, bad));
      assertThrows(IllegalArgumentException.class, () -> Spec.agm(bad));
      assertThrows(IllegalArgumentException.class, () -> new Spec(18, .01, bad, 1, z -> 12));
      assertThrows(
          IllegalArgumentException.class, () -> new Battery(new Spec(18, 0, 0, 1, z -> bad), 1));
    }
    assertThrows(IllegalArgumentException.class, () -> new Battery(NOMINAL, 1.01));
    assertThrows(IllegalArgumentException.class, () -> new Spec(0, 0, 0, 1, z -> 12));
    assertThrows(IllegalArgumentException.class, () -> new Spec(1, 0, 0, 0, z -> 12));
    assertEquals(initial, cell.state());
  }
}
