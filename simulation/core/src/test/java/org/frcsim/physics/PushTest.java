// 用两台实体底盘和预先固定的轮端转矩复现追尾、离地和着陆。
// 重跑时只改变空中的驱动。检查整车质心和角动量，不把车头俯仰当成空中加速。
package org.frcsim.physics;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.SwerveChassis.Input;
import org.frcsim.physics.SwerveChassis.State;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

class PushTest {
  private record Trial(
      double hit, double takeoff, List<State> flight, State landing, double peak) {}

  private static Trial run(double dt, boolean ramp, boolean chase, boolean release) {
    try (var world = new MujocoWorld(dt)) {
      if (ramp) {
        world.ramp("bump", RampRig.BUMP);
      }

      var spec = new RampRig().spec();
      var car = world.car("lead", spec, new Pose(-2, 0, 0));
      var opponent = world.car("chaser", spec, new Pose(-4.5, 0, 0));
      double collision = 0;
      double takeoff = 0;
      double peak = 0;
      List<State> flight = new ArrayList<>();
      State landing = null;

      // 对手在 1.45 秒收杆。本车只按时间表在 1.575 秒选择继续驱动或收杆。
      for (int step = 0; step < Math.round(4 / dt); step++) {
        double drive = .26;

        if (release && step >= Math.round(1.575 / dt)) {
          drive = 0;
        }

        double pursuit = 0;

        if (chase && step < Math.round(1.45 / dt)) {
          pursuit = 2.25;
        }

        car.drive(Collections.nCopies(4, new Input(drive, 0)));
        opponent.drive(Collections.nCopies(4, new Input(pursuit, 0)));
        var events = world.step();
        var state = car.state();

        RampRig.assertLoads(state);
        RampRig.assertLoads(opponent.state());

        if (!events.isEmpty() && collision == 0) {
          collision = world.time();
        }

        if (landing == null && events.isEmpty() && RampRig.airborne(state)) {
          if (flight.isEmpty()) {
            takeoff = world.time();
          }

          flight.add(state);
          peak = Math.max(peak, state.spatial().center().z());
        } else if (!flight.isEmpty() && landing == null) {
          if (flight.size() * dt < .020) {
            flight.clear();
          } else if (state.groundedMask() != 0
              || !state.spatial().contacts().isEmpty()
              || !events.isEmpty()) {
            landing = state;
            break;
          }
        }
      }

      return new Trial(collision, takeoff, flight, landing, peak);
    }
  }

  @Tag("world")
  @Test
  void bothThePushAndTheRampAreNecessary() {
    double dt = .001;
    var solo = run(dt, true, false, false);
    var flat = run(dt, false, true, false);

    assertEquals(0, solo.hit);
    assertTrue(flat.hit > 0);
    assertTrue(solo.flight.size() * dt < .020);
    assertTrue(flat.flight.size() * dt < .020);
  }

  @Test
  void airborneWheelsSpinWithoutMovingTheCenterOfMass() {
    double dt = .001;
    var on = run(dt, true, true, false);
    var off = run(dt, true, true, true);

    assertTrue(on.hit > 0 && on.takeoff > on.hit && on.takeoff < 1.575);
    assertNotNull(on.landing);
    assertNotNull(off.landing);
    assertTrue(on.landing.groundedMask() != 0);
    assertEquals(on.takeoff, off.takeoff);

    // 改变空中轮速会改变车身俯仰，两次着陆时刻可能不同。只比较两次都没有接触地面的时段。
    var initial = on.flight.getFirst().spatial();
    int n = Math.min(on.flight.size(), off.flight.size());

    assertTrue(n * dt >= .020);

    double wheelDelta = 0;
    double angleDelta = 0;

    for (int i = 0; i < n; i++) {
      var a = on.flight.get(i);
      var b = off.flight.get(i);

      if (i * dt + on.takeoff < 1.575) {
        assertEquals(a, b);
      }

      for (var state : List.of(a, b)) {
        var body = state.spatial();
        var v = body.centerVelocity();
        double t = i * dt;

        assertEquals(initial.centerVelocity().x(), v.x(), 1e-6);
        assertEquals(initial.centerVelocity().y(), v.y(), 1e-6);
        assertEquals(initial.centerVelocity().z() - 9.81 * t, v.z(), 1e-6);
        assertEquals(
            initial.center().z() + initial.centerVelocity().z() * t - 4.905 * t * t,
            body.center().z(),
            .003);
        assertEquals(initial.angularMomentum().x(), body.angularMomentum().x(), 1e-5);
        assertEquals(initial.angularMomentum().y(), body.angularMomentum().y(), 1e-5);
        assertEquals(initial.angularMomentum().z(), body.angularMomentum().z(), 1e-5);
      }

      assertEquals(a.spatial().centerVelocity().x(), b.spatial().centerVelocity().x(), 1e-6);

      var driven = a.wheels().getFirst();
      var coast = b.wheels().getFirst();
      wheelDelta =
          Math.max(wheelDelta, Math.abs(driven.radiansPerSecond() - coast.radiansPerSecond()));
      angleDelta = Math.max(angleDelta, Math.abs(driven.radians() - coast.radians()));
    }

    assertTrue(wheelDelta > 1);
    assertTrue(angleDelta > .05);

    System.out.printf(
        "dt %.4f hit %.4f takeoff %.4f airborne %.4f peak %.5f landing %.5f mask %d delta %.4f rad/s %.5f rad%n",
        dt,
        on.hit,
        on.takeoff,
        n * dt,
        on.peak,
        on.landing.pose().x(),
        on.landing.groundedMask(),
        wheelDelta,
        angleDelta);
  }
}
