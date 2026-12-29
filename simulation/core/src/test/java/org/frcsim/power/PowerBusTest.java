// 在手动时钟下对照独立支路、电量与电池端电压。
// 覆盖缺首值、过期、回馈、恢复、时钟倒退和两个世界的供电隔离。
package org.frcsim.power;

import static org.junit.jupiter.api.Assertions.*;

import org.frcsim.power.Battery.Spec;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

class PowerBusTest {
  private double time;
  private final Battery cell = new Battery(Spec.agm(.015), 1);
  private final PowerBus bus = new PowerBus(() -> time, PowerBus.dynamic(cell), 5);

  @Test
  void chargeAndEnergyAreOnlyAppliedOncePerSnapshot() {
    var one = bus.register("MotorA", .005);
    var two = bus.register("MotorB", .01);

    assertEquals(12.725, bus.volts(), 1e-10);

    one.publish(bus.volts(), 80, true);
    two.publish(bus.volts(), -20, true);
    var first = bus.sample();

    assertTrue(first.complete());
    assertEquals(85, first.amps());
    assertEquals(-20, first.devices().get(1).signedAmps());
    assertEquals(0, first.devices().get(1).drawnAmps());

    for (int i = 0; i < 50; i++) {
      time += .005;
      one.publish(bus.volts(), 10, true);
      time += .005;
      one.publish(bus.volts(), 80, true);
      two.publish(bus.volts(), -20, true);
      var sample = bus.sample();

      assertTrue(sample.complete());
      assertEquals(85 * time / 3600, sample.ampHours(), 1e-12);
      assertEquals(80 * time / 3600, sample.devices().getFirst().ampHours(), 1e-12);
      assertEquals(5 * time / 3600, sample.devices().getLast().ampHours(), 1e-12);
      assertEquals(cell.state().ampHours(), sample.ampHours(), 1e-12);
      assertEquals(cell.state().wattHours(), sample.wattHours(), 1e-12);
    }

    time += .01;
    one.publish(bus.volts(), 0, true);
    two.publish(bus.volts(), 60, true);
    var swap = bus.sample();

    assertEquals(65, swap.amps());
    assertEquals(.3, swap.voltage().after() - swap.voltage().before(), 1e-10);
    assertEquals(0, swap.devices().get(1).ampHours());
    assertEquals(cell.state().wattHours(), swap.wattHours(), 1e-12);
  }

  @Test
  void aLostCurrentIsHeldButNeverReportedAsFresh() {
    var left = bus.register("Left", .005);
    var right = bus.register("Right", .01);

    assertFalse(bus.sample().complete());

    left.publish(12, 65, true);
    right.publish(12, 10, true);

    assertTrue(bus.sample().complete());

    time = .010;
    assertTrue(bus.sample().complete());

    time = .0101;
    var stale = bus.sample();

    assertFalse(stale.complete());
    assertFalse(stale.devices().get(0).valid());
    assertTrue(stale.devices().get(1).valid());

    left.publish(10, 0, false);
    var failed = bus.sample();

    assertFalse(failed.complete());
    assertEquals(80, failed.amps());
    assertEquals(.0101, failed.devices().get(0).ageSeconds(), 1e-10);
    assertEquals(10, failed.devices().get(0).deliveredVolts());

    time = .05;
    left.publish(10, Double.NaN, true);
    var both = bus.sample();

    assertFalse(both.complete());
    assertFalse(both.devices().get(0).valid());
    assertFalse(both.devices().get(1).valid());
    assertEquals(80, both.amps());
    assertEquals(80 * .05 / 3600, both.ampHours(), 1e-12);

    left.publish(11, 40, true);
    right.publish(11, 0, true);

    assertTrue(bus.sample().complete());
    assertEquals(45, bus.sample().amps());
  }

  @Test
  void otherCarsAndBackwardsTimeDoNotChangeTheEnergyAccount() {
    var otherBus = new PowerBus(() -> time, PowerBus.instantaneous(a -> 12 - .02 * a), 0);
    var motor = otherBus.register("Motor", .005);

    motor.publish(12, 150, true);

    assertEquals(9, otherBus.sample().voltage().after());
    assertEquals(5, bus.sample().amps());

    time = 1;
    var charged = bus.sample();

    assertEquals(5. / 3600, charged.ampHours(), 1e-12);

    time = .9;
    assertFalse(bus.sample().complete());

    time = Double.NaN;
    assertFalse(bus.sample().complete());

    time = 1.1;

    assertEquals(5.5 / 3600, bus.sample().ampHours(), 1e-12);
    assertThrows(IllegalStateException.class, () -> bus.register("Late", .005));
    assertEquals(9, otherBus.volts());
  }

  @Tag("mechanism")
  @Test
  void deviceNamesAndPeriodsAreCheckedAtRegistration() {
    bus.register("Left", .005);

    assertThrows(IllegalArgumentException.class, () -> bus.register("Left", .005));
    assertThrows(IllegalArgumentException.class, () -> bus.register("Auxiliary", .005));
    assertThrows(IllegalArgumentException.class, () -> bus.register("Right", 0));
    assertThrows(IllegalArgumentException.class, () -> bus.register("Right", Double.NaN));
  }
}
