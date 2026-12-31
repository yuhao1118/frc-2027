// 用真实轮端转矩驱动的纯库试验。起步后只改输入，检查出入坡、飞行和落地。
// 有外部碰撞的题目单独记录，守恒量均按质心计算。
package org.frcsim.physics;

import static org.frcsim.physics.RampRig.*;
import static org.junit.jupiter.api.Assertions.*;

import java.util.Collections;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.MujocoWorld.Velocity;
import org.frcsim.physics.SwerveChassis.Input;
import org.frcsim.physics.SwerveChassis.State;
import org.frcsim.swerve.ChassisSpec;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class RampMotionTest {
  private static final Pose START = new Pose(-3.5, 0, 0);

  @Test
  void overlapIsRejectedBeforeTheFirstStep() {
    try (var a = arena(STEP)) {
      assertThrows(
          IllegalArgumentException.class, () -> a.ramp("second", ramp(new Pose(.95, .9, .7))));

      var spec = new RampRig().spec();
      var corner = new Pose(1.1, 0, Math.PI / 4);

      assertThrows(IllegalArgumentException.class, () -> a.car("bad", spec, corner));
      assertThrows(IllegalArgumentException.class, () -> a.checkFootprint("bad", corner, .9, .9));

      a.car("drive", spec, START);
      assertThrows(IllegalStateException.class, () -> a.ramp("late", ramp(new Pose(5, 0, 0))));
    }
  }

  @Tag("world")
  @Test
  void frictionlessInclineAcceleratesDownhill() {
    double dt = .001;

    try (var a = new MujocoWorld(dt)) {
      a.ramp("long", new Ramp(ORIGIN, 12, 2, 0, 1.55, ANGLE));
      var rig = new RampRig();
      rig.friction = 0;
      var car = a.car("drive", rig.spec(), new Pose(-6.6, 0, 0), new Velocity(3.5, 0, 0));
      var state = car.state();
      double checked = 0;

      for (int i = 0; i < 3 / dt; i++) {
        var prev = state;
        assertTrue(a.step().isEmpty());

        state = car.state();
        var m = state.spatial();

        assertEquals("", m.firstFault());

        if (state.pose().x() < -5.1 || prev.groundedMask() != 15 || state.groundedMask() != 15) {
          continue;
        }

        assertEquals(-ANGLE, m.pitch(), .001);

        var v = m.centerVelocity();
        var v0 = prev.spatial().centerVelocity();
        double downhill =
            -((v.x() - v0.x()) * Math.cos(ANGLE) + (v.z() - v0.z()) * Math.sin(ANGLE)) / dt;

        assertEquals(9.81 * Math.sin(ANGLE), downhill, .02 * 9.81 * Math.sin(ANGLE));

        checked += dt;
      }

      assertTrue(checked > 1, "恒坡数据 " + checked);
    }
  }

  // 用坡脚前实测速度复现慢推。极小偏航能把两轮同时触棱变成交替触棱。
  @Test
  void walkingSpeedDoesNotLaunchTheRobotAtTheLipOrMountingPlate() {
    double dt = .001;

    for (double yaw : new double[] {0, .001, -.002}) {
      try (var a = arena(dt)) {
        var car =
            a.car("drive", new RampRig().spec(), new Pose(-1.70, 0, yaw), new Velocity(.85, 0, 0));
        int flight = 0;
        boolean entered = false;

        for (int i = 0; i < 5 / dt && car.state().pose().x() < 1; i++) {
          var s = run(a, car, .865);

          if (!entered && s.pose().x() > -1) {
            assertEquals(.85, s.fieldVelocity().vx(), .02);

            entered = true;
          }

          if (airborne(s)) {
            flight++;
          } else {
            flight = 0;
          }

          assertTrue(flight * dt < .020);
        }

        assertTrue(entered && car.state().pose().x() >= 1);
      }
    }
  }

  @Tag("world")
  @ParameterizedTest
  @ValueSource(doubles = {-1, 1})
  void slowCrossingFollowsTheLeadingAxle(double direction) {
    try (var a = arena(STEP)) {
      var car = a.car("drive", new RampRig().spec(), new Pose(-3.5 * direction, 0, 0));
      double high = 0;
      double low = 0;
      int first = 0;

      for (int i = 0; i < 10500; i++) {
        var s = run(a, car, .70 * direction);
        var m = s.spatial();

        assertFalse(airborne(s));
        assertEquals(0, m.roll(), Math.toRadians(.5));

        high = Math.min(high, m.pitch() * direction);

        if (high < -.1) {
          low = Math.max(low, m.pitch() * direction);
        }

        if (first == 0) {
          for (int j = 0; j < 4; j++) {
            if ((s.wheels().get(j).faces() & Ramp.SLOPE) != 0) {
              first |= 1 << j;
            }
          }
        }

        if (s.pose().x() * direction > 1.4) {
          break;
        }
      }

      if (direction > 0) {
        assertEquals(3, first);
      } else {
        assertEquals(12, first);
      }

      assertTrue(high < -.2 && low > .2);
      assertTrue(car.state().pose().x() * direction > 1.4);
      assertEquals(0, car.state().spatial().origin().z(), .0005);
    }
  }

  @Tag("world")
  @Test
  void oneSideFirstAndVerticalEndFace() {
    double[] peak = new double[2];

    for (int i = 0; i < 2; i++) {
      int sign = 2 * i - 1;

      try (var a = arena(STEP)) {
        var car = a.car("drive", new RampRig().spec(), new Pose(-3.5, .65 * sign, 0));
        boolean uneven = false;
        boolean firstLanding = false;

        for (int j = 0; j < 7750; j++) {
          var s = run(a, car, 1);
          int mask = s.groundedMask();

          if (mask != 0 && mask != 15) {
            uneven = true;
          }

          if (Integer.bitCount(mask) == 1) {
            firstLanding = true;
          }

          peak[i] = Math.max(peak[i], -sign * s.spatial().roll());

          if (s.pose().x() > 1.4) {
            break;
          }
        }

        assertTrue(uneven && firstLanding);
        assertTrue(peak[i] > .12);
        assertTrue(car.state().pose().x() > 1.4);
      }
    }

    assertEquals(peak[0], peak[1], .015);

    try (var a = arena(STEP)) {
      var car = a.car("drive", new RampRig().spec(), new Pose(0, -2.5, Math.PI / 2));
      boolean side = false;

      for (int i = 0; i < 3250; i++) {
        var s = run(a, car, .9);

        for (var touch : s.spatial().contacts()) {
          side |= (touch.faces() & Ramp.SIDE) != 0;
        }

        assertTrue(s.pose().y() < -1.15);
        assertTrue(s.spatial().origin().z() < .005);
      }

      assertTrue(side);
    }
  }

  private record Flight(
      double takeoff, double duration, double landing, double height, double impulse) {}

  private Flight crossing(double dt, double freeSpeed) {
    try (var a = arena(dt)) {
      var car = a.car("drive", new RampRig().spec(), START);
      double start = 0;
      double longest = 0;
      double peak = 0;
      double air = 0;
      double landed = 0;
      double landingX = 0;
      double impulse = 0;
      double gap = 0;
      double entry = 0;
      boolean over = false;

      for (int i = 0; i < 12 / dt; i++) {
        var s = run(a, car, freeSpeed);
        var m = s.spatial();

        if (s.pose().x() < -.905) {
          entry = s.fieldVelocity().vx();
        }

        peak = Math.max(peak, m.origin().z());

        for (var w : s.wheels()) {
          gap = Math.min(gap, w.gap());
        }

        if (airborne(s)) {
          air += dt;

          if (start == 0) {
            start = a.time();
          }

          if (air > longest) {
            longest = air;
          }
        } else {
          if (air >= .020) {
            System.out.printf("  %.5f..%.5f%n", a.time() - air, a.time() - dt);
          }

          air = 0;
        }

        if (start > 0 && landed == 0 && (s.groundedMask() != 0 || !m.contacts().isEmpty())) {
          landed = a.time();
          landingX = s.pose().x();
        }

        if (landed != 0 && a.time() - landed < .025 - 1e-8) {
          for (var w : s.wheels()) {
            impulse += w.normalImpulse();
          }

          for (var p : m.parts()) {
            impulse += p.normalImpulse();
          }
        }

        if (s.pose().x() > 1.4) {
          over = true;
          break;
        }
      }

      assertTrue(over);

      var result = new Flight(start, longest, landingX, peak, impulse);
      System.out.printf(
          "dt %.5f target %.3f entry %.4f min %.6f %s%n", dt, freeSpeed, entry, gap, result);
      return result;
    }
  }

  @Tag("world")
  @Test
  void speedSweepAndStepConvergence() {
    assertEquals(0, crossing(STEP, .70).duration());

    double shortFlight = crossing(STEP, .80).duration();
    assertTrue(shortFlight > 0 && shortFlight < .020);

    for (double speed : new double[] {1, 1.5, 2.5, 3}) {
      assertTrue(crossing(STEP, speed).duration() >= .020);
    }

    var full = crossing(STEP, 2);
    var half = crossing(STEP / 2, 2);

    assertTrue(full.duration() > .1 && half.duration() > .1);
    assertEquals(full.duration(), half.duration(), .010);
    assertEquals(full.landing(), half.landing(), .05);
    assertEquals(full.height(), half.height(), .005);
    assertTrue(full.impulse() > 0 && half.impulse() > 0);
  }

  private double energy(ChassisSpec spec, State state) {
    var m = state.spatial();
    var v = m.centerVelocity();
    double energy =
        spec.massKg()
                * (9.81 * m.center().z() + (v.x() * v.x() + v.y() * v.y() + v.z() * v.z()) / 2)
            + spec.inertia() * Math.pow(state.fieldVelocity().omega(), 2) / 2
            + spec.underbody().pitchInertia()
                * m.angularVelocity().y()
                * m.angularVelocity().y()
                / 2
            + spec.underbody().rollInertia()
                * m.angularVelocity().x()
                * m.angularVelocity().x()
                / 2;

    for (var w : state.wheels()) {
      energy += spec.wheelDynamics().inertia() * Math.pow(w.radiansPerSecond(), 2) / 2;
    }

    return energy;
  }

  @Tag("world")
  @Test
  void coastingDoesNotGenerateEnergy() {
    double dt = .001;

    try (var a = arena(dt)) {
      var spec = new RampRig().spec();
      var car = a.car("coast", spec, new Pose(-1.2, 0, 0), new Velocity(3.6, 0, 0));
      double start = energy(spec, car.state());
      double highest = 0;

      for (int i = 0; i < 4 / dt; i++) {
        assertTrue(a.step().isEmpty());

        var state = car.state();
        assertLoads(state);

        highest = Math.max(highest, energy(spec, state));

        if (state.pose().x() > 1.2) {
          break;
        }
      }

      System.out.printf(
          "coast dt=%.5f x %.3f energy %.2f crest %.2f final %.2f%n",
          dt, car.state().pose().x(), start, highest, energy(spec, car.state()));

      assertTrue(car.state().pose().x() > 1.2);
      assertTrue(highest <= 1.01 * start);
    }
  }

  @Tag("world")
  @Test
  void repeatedPassesComeBackToRest() {
    try (var a = arena(STEP)) {
      var car = a.car("drive", new RampRig().spec(), new Pose(-1.8, 0, 0));

      for (int i = 0; i < 10; i++) {
        double direction = 1 - 2 * (i % 2);

        for (int j = 0; j < 3750 && car.state().pose().x() * direction < 1.25; j++) {
          run(a, car, direction * 1.8);
        }

        System.out.printf("cycle %d %s%n", i, car.state().pose());
        assertTrue(car.state().pose().x() * direction >= 1.25);
      }

      for (int i = 0; i < 1000; i++) {
        run(a, car, 0);
      }

      var result = car.state();

      assertEquals(0, result.fieldVelocity().vx(), .001);
      assertEquals(0, result.spatial().origin().z(), .0005);
      assertEquals(15, result.groundedMask());

      for (var wheel : result.wheels()) {
        assertEquals(0, wheel.tractionImpulse(), 1e-5);
      }
    }
  }

  @Test
  void excessiveTiltKeepsFirstInvalidStep() {
    try (var a = arena(STEP)) {
      var car = a.car("drive", new RampRig().spec(), START);
      String first = "";

      for (int i = 0; i < 1300; i++) {
        drive(car, 4.8);
        a.step();
        var m = car.state().spatial();

        if (!m.firstFault().isEmpty()) {
          if (first.isEmpty()) {
            first = m.firstFault();

            assertTrue(Math.abs(m.pitch()) > Math.toRadians(30));
            assertTrue(first.startsWith("t=" + a.time() + " "));
          }

          assertEquals(first, m.firstFault());
        }
      }

      assertFalse(first.isEmpty());
    }
  }

  @Test
  void invalidTorqueDoesNotPublishAFreshState() {
    try (var world = arena(STEP)) {
      var car = world.car("A", new RampRig().spec(), START);
      world.step();
      var valid = car.state();
      car.drive(Collections.nCopies(4, new Input(Double.MAX_VALUE, 0)));

      assertThrows(IllegalStateException.class, world::step);
      assertSame(valid, car.state());
    }
  }

  @Tag("world")
  @Test
  void wornTireAlsoLosesTractionOnAnIncline() {
    double grip = .96;
    var rig = new RampRig();
    rig.friction = grip;

    try (var world = new MujocoWorld(STEP)) {
      world.ramp("long", new Ramp(ORIGIN, 12, 2, 0, 1.55, ANGLE));
      var car = world.car("swerve", rig.spec(), new Pose(-6.6, 0, 0));

      // 先以低速爬到恒坡段，避开坡口的碰撞和暂时卸载，再在两种轮胎上给相同转矩。
      for (int i = 0; i < 2000; i++) {
        drive(car, 1.4);
        world.step();
      }

      assertEquals(-ANGLE, car.state().spatial().pitch(), .001);

      car.drive(Collections.nCopies(4, new Input(14, 0)));
      int saturated = 0;

      for (int i = 0; i < 1600 && car.state().pose().x() < -2; i++) {
        world.step();
        var state = car.state();

        assertEquals("", state.spatial().firstFault());

        if (i < 100
            || state.groundedMask() != 15
            || Math.abs(state.spatial().pitch() + ANGLE) > .001) {
          continue;
        }

        for (var wheel : state.wheels()) {
          if ((wheel.faces() & Ramp.SLOPE) == 0 || Math.abs(wheel.longitudinalSlip()) < 1) {
            continue;
          }

          assertEquals(grip, wheel.tractionImpulse() / wheel.normalImpulse(), 1e-4);

          saturated++;
        }
      }

      assertTrue(saturated > 100);
    }
  }
}
