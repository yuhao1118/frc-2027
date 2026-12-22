// 用真实轮端转矩驱动的纯库试验。起步后只改输入，检查出入坡、飞行和落地。
// 有外部碰撞的题目单独记录，守恒量均按质心计算。
package org.frcsim;

import static org.frcsim.RampRig.*;
import static org.junit.jupiter.api.Assertions.*;

import java.util.Collections;
import org.frcsim.Arena.Pose;
import org.frcsim.Arena.Velocity;
import org.frcsim.ChassisSpec.Part;
import org.frcsim.SwerveChassis.Input;
import org.frcsim.SwerveChassis.State;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class RampMotionTest {
  private static final Pose START = new Pose(-3.5, 0, 0);

  @Test
  void overlapIsRejectedBeforeTheFirstStep() {
    var a = arena(STEP);
    assertThrows(
        IllegalArgumentException.class, () -> a.ramp("second", ramp(new Pose(.95, .9, .7))));
    var spec = new RampRig().spec();
    var corner = new Pose(1.1, 0, Math.PI / 4);
    assertThrows(IllegalArgumentException.class, () -> a.car("bad", spec, corner));
    assertThrows(IllegalArgumentException.class, () -> a.checkFootprint("bad", corner, .9, .9));
    a.car("drive", spec, START);
    assertThrows(IllegalStateException.class, () -> a.ramp("late", ramp(new Pose(5, 0, 0))));
  }

  @Test
  void distantRampLeavesFlatRoadUnchanged() {
    var rig = new RampRig();
    rig.wear = .004;
    var near = arena(STEP);
    var flat = new Arena(STEP);
    var at = new Pose(-4, 3, 0);
    var a = near.car("drive", rig.spec(), at);
    var b = flat.car("drive", rig.spec(), at);
    for (int i = 0; i < 4000; i++) {
      near.step();
      flat.step();
    }
    assertEquals(-.004, a.state().spatial().origin().z(), 1e-12);
    for (int i = 0; i < 1600; i++) {
      assertEquals(run(near, a, 2), run(flat, b, 2));
    }
  }

  @ParameterizedTest
  @ValueSource(doubles = {.0025, .00125})
  void frictionlessInclineAcceleratesDownhill(double dt) {
    var a = new Arena(dt);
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
      if (state.pose().x() < -5.1 || prev.groundedMask() != 15 || state.groundedMask() != 15)
        continue;
      assertEquals(-ANGLE, m.pitch(), .001);
      var delta = m.centerVelocity().minus(prev.spatial().centerVelocity());
      double downhill = -(delta.x() * Math.cos(ANGLE) + delta.z() * Math.sin(ANGLE)) / dt;
      assertEquals(9.81 * Math.sin(ANGLE), downhill, .02 * 9.81 * Math.sin(ANGLE));
      checked += dt;
    }
    assertTrue(checked > 1, "恒坡数据 " + checked);
  }

  @ParameterizedTest
  @ValueSource(doubles = {-1, 1})
  void slowCrossingFollowsTheLeadingAxle(double direction) {
    var a = arena(STEP);
    var car = a.car("drive", new RampRig().spec(), new Pose(-3.5 * direction, 0, 0));
    double high = 0;
    double low = 0;
    int first = 0;
    for (int i = 0; i < 4200; i++) {
      var s = run(a, car, .70 * direction);
      var m = s.spatial();
      assertFalse(airborne(s));
      assertEquals(0, m.roll(), Math.toRadians(.5));
      high = Math.min(high, m.pitch() * direction);
      if (high < -.1) low = Math.max(low, m.pitch() * direction);
      if (first == 0) {
        for (int j = 0; j < 4; j++) {
          if ((s.wheels().get(j).faces() & Ramp.SLOPE) != 0) first |= 1 << j;
        }
      }
      if (s.pose().x() * direction > 1.4) break;
    }
    if (direction > 0) assertEquals(3, first);
    else assertEquals(12, first);
    assertTrue(high < -.2 && low > .2);
    assertTrue(car.state().pose().x() * direction > 1.4);
    assertEquals(0, car.state().spatial().origin().z(), .0005);
  }

  @Test
  void oneSideFirstAndVerticalEndFace() {
    double[] peak = new double[2];
    for (int i = 0; i < 2; i++) {
      int sign = 2 * i - 1;
      var a = arena(STEP);
      var car = a.car("drive", new RampRig().spec(), new Pose(-3.5, .65 * sign, 0));
      boolean uneven = false;
      boolean firstLanding = false;
      for (int j = 0; j < 3100; j++) {
        var s = run(a, car, 1);
        int mask = s.groundedMask();
        if (mask != 0 && mask != 15) uneven = true;
        if (Integer.bitCount(mask) == 1) firstLanding = true;
        peak[i] = Math.max(peak[i], -sign * s.spatial().roll());
        if (s.pose().x() > 1.4) break;
      }
      assertTrue(uneven && firstLanding);
      assertTrue(peak[i] > .12);
      assertTrue(car.state().pose().x() > 1.4);
    }
    assertEquals(peak[0], peak[1], .015);

    var a = arena(STEP);
    var car = a.car("drive", new RampRig().spec(), new Pose(0, -2.5, Math.PI / 2));
    boolean side = false;
    for (int i = 0; i < 1300; i++) {
      var s = run(a, car, .9);
      for (var touch : s.spatial().contacts()) side |= (touch.faces() & Ramp.SIDE) != 0;
      assertTrue(s.pose().y() < -1.15);
      assertTrue(s.spatial().origin().z() < .005);
    }
    assertTrue(side);
  }

  private record Flight(
      double takeoff, double duration, double landing, double height, double impulse) {}

  private Flight crossing(double dt, double freeSpeed) {
    var a = arena(dt);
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
      if (s.pose().x() < -.905) entry = s.fieldVelocity().vx();
      peak = Math.max(peak, m.origin().z());
      for (var w : s.wheels()) gap = Math.min(gap, w.gap());
      if (airborne(s)) {
        air += dt;
        if (start == 0) start = a.time();
        if (air > longest) longest = air;
      } else {
        if (air >= .020) System.out.printf("  %.5f..%.5f%n", a.time() - air, a.time() - dt);
        air = 0;
      }
      if (start > 0 && landed == 0 && (s.groundedMask() != 0 || !m.contacts().isEmpty())) {
        landed = a.time();
        landingX = s.pose().x();
      }
      if (landed != 0 && a.time() - landed < .025 - 1e-8) {
        for (var w : s.wheels()) impulse += w.normalImpulse();
        for (var p : m.parts()) impulse += p.normalImpulse();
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

  @Test
  void speedSweepAndStepConvergence() {
    assertEquals(0, crossing(STEP, .70).duration());
    double shortFlight = crossing(STEP, .82).duration();
    assertTrue(shortFlight > 0 && shortFlight < .020);
    for (double speed : new double[] {1, 1.5, 2, 2.5, 3, 3.25}) {
      assertTrue(crossing(STEP, speed).duration() >= .020);
    }
    var full = crossing(STEP, 2.8);
    var half = crossing(STEP / 2, 2.8);
    assertTrue(full.duration() > .1 && half.duration() > .1);
    assertEquals(full.duration(), half.duration(), .010);
    assertEquals(full.landing(), half.landing(), .05);
    assertEquals(full.height(), half.height(), .005);
    assertTrue(full.impulse() > 0 && half.impulse() > 0);
  }

  @Test
  void brakingFreeWheelsCannotStopTheAirborneBody() {
    var a = arena(STEP);
    var b = arena(STEP);
    var spec = new RampRig().spec();
    var free = a.car("free", spec, START);
    var brake = b.car("brake", spec, START);
    while (a.time() < 2) {
      var initial = run(a, free, 2.8);
      assertEquals(initial, run(b, brake, 2.8));
      if (airborne(initial)) break;
    }
    var initial = free.state();
    assertTrue(airborne(initial));
    var center = initial.spatial().center();
    var v = initial.spatial().centerVelocity();
    double start = a.time();
    double difference = 0;
    double wheelChange = 0;
    double after = 0;
    for (int i = 0; i < 140; i++) {
      var s = run(a, free, 2.8);
      var stopped = run(b, brake, 0);
      double elapsed = a.time() - start;
      if (s.groundedMask() != 0
          || stopped.groundedMask() != 0
          || !s.spatial().contacts().isEmpty()
          || !stopped.spatial().contacts().isEmpty()) after = elapsed;
      if (after > 0) {
        difference =
            Math.max(difference, Math.abs(s.fieldVelocity().vx() - stopped.fieldVelocity().vx()));
        continue;
      }
      for (var state : new State[] {s, stopped}) {
        var m = state.spatial();
        assertEquals(v.x(), m.centerVelocity().x(), 1e-6);
        assertEquals(v.y(), m.centerVelocity().y(), 1e-6);
        assertEquals(initial.fieldVelocity().omega(), state.fieldVelocity().omega(), 1e-6);
        assertEquals(v.z() - 9.81 * elapsed, m.centerVelocity().z(), 1e-6);
        assertEquals(center.x() + v.x() * elapsed, m.center().x(), 1e-6);
        assertEquals(
            center.z() + v.z() * elapsed - 4.905 * elapsed * elapsed, m.center().z(), .003);
      }
      wheelChange =
          Math.max(
              wheelChange,
              Math.abs(
                  s.wheels().getFirst().radiansPerSecond()
                      - stopped.wheels().getFirst().radiansPerSecond()));
    }
    assertTrue(after > 0 && wheelChange > 10 && difference > .1);
  }

  private double energy(ChassisSpec spec, State state) {
    var m = state.spatial();
    var v = m.centerVelocity();
    double energy =
        spec.massKg() * (9.81 * m.center().z() + v.dot(v) / 2)
            + spec.inertia() * Math.pow(state.fieldVelocity().omega(), 2) / 2
            + spec.underbody().pitchInertia() * m.pitchRate() * m.pitchRate() / 2
            + spec.underbody().rollInertia() * m.rollRate() * m.rollRate() / 2;
    for (var w : state.wheels())
      energy += spec.wheelInertia() * Math.pow(w.radiansPerSecond(), 2) / 2;
    return energy;
  }

  @ParameterizedTest
  @ValueSource(doubles = {.0025, .00125})
  void coastingDoesNotGenerateEnergy(double dt) {
    var a = arena(dt);
    var spec = new RampRig().spec();
    var car = a.car("coast", spec, new Pose(-1.2, 0, 0), new Velocity(3.6, 0, 0));
    double start = energy(spec, car.state());
    double highest = 0;
    for (int i = 0; i < 4 / dt; i++) {
      assertTrue(a.step().isEmpty());
      var state = car.state();
      assertLoads(state);
      highest = Math.max(highest, energy(spec, state));
      if (state.pose().x() > 1.2) break;
    }
    System.out.printf(
        "coast dt=%.5f x %.3f energy %.2f crest %.2f final %.2f%n",
        dt, car.state().pose().x(), start, highest, energy(spec, car.state()));
    assertTrue(car.state().pose().x() > 1.2);
    assertTrue(highest <= 1.01 * start);
  }

  @Test
  void repeatedPassesComeBackToRest() {
    var a = arena(STEP);
    var car = a.car("drive", new RampRig().spec(), new Pose(-1.8, 0, 0));
    for (int i = 0; i < 10; i++) {
      double direction = 1 - 2 * (i % 2);
      for (int j = 0; j < 1500 && car.state().pose().x() * direction < 1.25; j++)
        run(a, car, direction * 1.8);
      assertTrue(car.state().pose().x() * direction >= 1.25);
    }
    for (int i = 0; i < 400; i++) run(a, car, 0);
    var result = car.state();
    assertEquals(0, result.fieldVelocity().vx(), .001);
    assertEquals(0, result.spatial().origin().z(), .0005);
    assertEquals(15, result.groundedMask());
    for (var wheel : result.wheels()) assertEquals(0, wheel.tractionImpulse(), 1e-5);
  }

  @Test
  void excessiveTiltKeepsFirstInvalidStep() {
    var a = arena(STEP);
    var car = a.car("drive", new RampRig().spec(), START);
    String first = "";
    for (int i = 0; i < 520; i++) {
      drive(car, 4.8);
      a.step();
      var m = car.state().spatial();
      if (!m.firstFault().isEmpty()) {
        if (first.isEmpty()) {
          first = m.firstFault();
          assertTrue(Math.abs(m.pitch()) > Math.toRadians(30));
          assertTrue(first.startsWith("step " + (i + 1) + " "));
        }
        assertEquals(first, m.firstFault());
      }
    }
    assertFalse(first.isEmpty());
  }

  @Test
  void excessivePenetrationAndOverflowRevealTheResponsibleStep() {
    // 故意让一个伸出保险杠的错误部件插入坡顶，必须在第一步标错。
    var rig = new RampRig();
    rig.extras.add(new Part("wrongMount", 1.2, 0, .25, .25, .13, .02));
    var a = arena(STEP);
    var car = a.car("A", rig.spec(), new Pose(-1.2, 0, 0));
    a.step();
    assertTrue(car.state().spatial().firstFault().startsWith("step 1 车底穿入 wrongMount"));
    var b = arena(STEP);
    var invalid = b.car("B", new RampRig().spec(), START);
    b.step();
    invalid.drive(Collections.nCopies(4, new Input(0, Double.MAX_VALUE)));
    assertThrows(ArithmeticException.class, b::step);
    assertTrue(invalid.state().spatial().firstFault().startsWith("step 2 轮轴"));
    assertTrue(Double.isFinite(invalid.state().wheels().getFirst().radiansPerSecond()));
  }
}
