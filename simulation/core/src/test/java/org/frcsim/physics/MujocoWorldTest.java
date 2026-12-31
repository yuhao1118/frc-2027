// 用 50 kg 解析车和固定轮轴输入检查直行、侧滑、制动、碰撞和摆场。
// 用轮轴高度的质心近似等轮载小车，另以 20 cm 高的质心单独验证前后载荷转移。
package org.frcsim.physics;

import static org.junit.jupiter.api.Assertions.*;

import java.util.Collections;
import java.util.List;
import org.frcsim.physics.MujocoWorld.Phase;
import org.frcsim.physics.MujocoWorld.Point;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.MujocoWorld.Velocity;
import org.frcsim.physics.SwerveChassis.Input;
import org.frcsim.physics.SwerveChassis.State;
import org.frcsim.swerve.BrushTire;
import org.frcsim.swerve.ChassisSpec;
import org.frcsim.swerve.ChassisSpec.Part;
import org.frcsim.swerve.ChassisSpec.Steering;
import org.frcsim.swerve.ChassisSpec.Underbody;
import org.frcsim.swerve.ChassisSpec.Wheel;
import org.frcsim.swerve.ChassisSpec.WheelDynamics;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

class MujocoWorldTest {
  private static final Pose ORIGIN = new Pose(0, 0, 0);
  private static final List<Wheel> WHEELS =
      List.of(new Wheel(.3, .3), new Wheel(.3, -.3), new Wheel(-.3, .3), new Wheel(-.3, -.3));

  private static ChassisSpec spec(double friction, double height, List<Wheel> wheels) {
    return new ChassisSpec(
        50,
        8,
        new Part("Bumper", 0, 0, .9, .9, .1265, .127),
        .3,
        Underbody.estimate(height, .05, 8, .9, .9, .2, List.of()),
        new WheelDynamics(.05, .0025, 0, new BrushTire(8000, 6000, .01, .012), friction),
        new Steering(.01, 0),
        wheels);
  }

  @Test
  void almostUnloadedWheelStillRespectsGrip() {
    // 6770 种子实测。绝对冲量残差仅约 3.85e-9 N·s，比例却已超限。
    double limit = .232440654664704;
    assertFalse(MujocoTireContacts.withinGrip(limit * 1.0000165821, limit, .001));
    assertFalse(MujocoTireContacts.withinGrip(100.00002, 100, .001));
    assertFalse(MujocoTireContacts.withinGrip(1e-12, 0, .001));
    assertTrue(MujocoTireContacts.withinGrip(0, 0, .001));
    assertTrue(MujocoTireContacts.withinGrip(limit, limit, .001));
    assertTrue(MujocoTireContacts.withinGrip(limit + 1e-9, limit, .001));
  }

  private static void drive(SwerveChassis car, double torque) {
    car.drive(Collections.nCopies(4, new Input(torque, 0)));
  }

  private static State run(double dt, double duration, ChassisSpec spec, double torque) {
    try (var world = new MujocoWorld(dt)) {
      var car = world.car("drive", spec, ORIGIN);
      drive(car, torque);

      for (int i = 0; i < Math.round(duration / dt); i++) {
        assertTrue(world.step().isEmpty());

        int j = 0;

        for (var wheel : car.state().wheels()) {
          assertTrue(wheel.tractionImpulse() <= wheel.gripLimit() + 1e-6);
          assertEquals(spec.grip(j++) * wheel.normalImpulse(), wheel.gripLimit(), 1e-9);

          if (wheel.normalImpulse() == 0) {
            assertEquals(0, wheel.tractionImpulse());
          }
        }
      }

      assertEquals(duration, world.time(), 1e-9);
      assertTrue(car.state().spatial().firstFault().isEmpty());

      return car.state();
    }
  }

  @Test
  void staticAndRolling() {
    double dt = .001;
    var atRest = run(dt, 10, spec(1, .2, WHEELS), 0);

    assertEquals(0, atRest.pose().x(), 1e-8);
    assertEquals(0, atRest.pose().y(), 1e-8);
    assertEquals(0, atRest.spatial().origin().z(), .0005);

    for (var wheels : List.of(WHEELS, WHEELS.reversed())) {
      var chassis = spec(1, .05, wheels);
      var state = run(dt, 1, chassis, 1.35);

      assertEquals(state, run(dt, 1, chassis, 1.35));

      // 纯滚动时，每轮转动惯量折合 1 kg（I / r²）。四轮力矩折算成 4 × 1.35 / 0.05 = 108 N。
      // 等效质量为 54 kg，车从静止加速 1 s 后速度应为 2 m/s，行程为 1 m。
      assertEquals(2, state.fieldVelocity().vx(), .02);
      assertEquals(1, state.pose().x(), .01);
      assertEquals(0, state.pose().y(), .005);
      assertEquals(0, state.pose().yaw(), Math.toRadians(.2));

      for (var wheel : state.wheels()) {
        assertEquals(40, wheel.radiansPerSecond(), .4);
        assertEquals(20, wheel.radians(), .2);
      }

      // 打滑时车身加速度受限于 0.1g。按均分轮载估算，每轮摩擦力为 50 × 0.1g / 4 = 12.2625 N。
      // 余下的力矩让轮缘加速，0.2 s 后轮缘速度为 (27 − 12.2625) × 0.2 / 1 = 2.9475 m/s。
      var slip = run(dt, .2, spec(.1, .05, wheels), 1.35);
      assertEquals(.1962, slip.fieldVelocity().vx(), .003924);

      for (var w : slip.wheels()) {
        assertEquals(2.9475, w.radiansPerSecond() * .05, .05895);
      }

      System.out.printf(
          "dt %.4f rolling %.6f wheel %.4f low %.6f wheels %.6f / %.6f%n",
          dt,
          state.fieldVelocity().vx(),
          state.wheels().getFirst().radiansPerSecond(),
          slip.fieldVelocity().vx(),
          slip.wheels().getFirst().radiansPerSecond() * .05,
          slip.wheels().getLast().radiansPerSecond() * .05);
    }
  }

  @Tag("world")
  @Test
  void loadTransferAndRealAxles() {
    double dt = .001;
    var slip = run(dt, .2, spec(.1, .2, WHEELS), 1.35);

    assertEquals(.1962, slip.fieldVelocity().vx(), .003924);

    double mean =
        slip.wheels().stream().mapToDouble(w -> w.radiansPerSecond() * .05).average().orElseThrow();
    assertEquals(2.9475, mean, .05895);

    var fl = slip.wheels().getFirst();
    var br = slip.wheels().getLast();

    assertTrue(fl.normalNewtons() < fl.predictedNewtons());
    assertTrue(br.normalNewtons() > br.predictedNewtons());
    assertTrue(fl.radiansPerSecond() > br.radiansPerSecond());

    var zero = run(dt, .2, spec(0, .2, WHEELS), 1.35);

    assertEquals(0, zero.spatial().centerVelocity().x(), 1e-9);
    assertTrue(zero.wheels().getFirst().radians() > 2 * Math.PI);

    for (var w : zero.wheels()) {
      assertEquals(0, w.tractionImpulse());
    }
  }

  private static double brake(double dt, double grip, double vy) {
    try (var world = new MujocoWorld(dt)) {
      var car = world.car("brake", spec(grip, .2, WHEELS), ORIGIN, new Velocity(0, vy, 0));
      double peak = 0;
      double previous = vy;

      for (int i = 0; i < Math.round(1 / dt); i++) {
        world.step();
        var state = car.state();
        var now = state.spatial().centerVelocity().y();

        assertTrue(now >= -1e-6, "无输入时侧滑不能反转 " + now);

        peak = Math.max(peak, (previous - now) / dt);
        previous = now;

        if (i == 50 && vy > 1) {
          for (var w : state.wheels()) {
            assertTrue(w.normalImpulse() > 0);
            assertEquals(grip, w.tractionImpulse() / w.normalImpulse(), 1e-5);
          }
        }
      }

      assertTrue(previous < .001);

      System.out.printf(
          "dt %.4f grip %.2f side %.3f peak %.4f travel %.6f%n",
          dt, grip, vy, peak, car.state().pose().y());
      return car.state().pose().y();
    }
  }

  @Tag("world")
  @Test
  void lessGripMeansLongerSkid() {
    double dt = .001;

    assertTrue(brake(dt, .96, 2) > brake(dt, 1.2, 2));
    assertTrue(brake(dt, 1.2, .005) < .001);

    double lastDistance = 0;

    for (double grip : List.of(1.2, .96)) {
      try (var world = new MujocoWorld(dt)) {
        var car = world.car("brake", spec(grip, .2, WHEELS), ORIGIN);
        drive(car, 3);

        for (int i = 0; i < Math.round(.6 / dt); i++) {
          world.step();
        }

        assertTrue(car.state().fieldVelocity().vx() > 2);

        drive(car, -6);
        double peak = 0;
        double start = car.state().pose().x();
        double distance = 0;

        for (int i = 0; i < Math.round(.5 / dt); i++) {
          double before = car.state().spatial().centerVelocity().x();
          world.step();
          var s = car.state();
          distance = Math.max(distance, s.pose().x() - start);
          peak = Math.max(peak, (before - s.spatial().centerVelocity().x()) / dt);

          for (var w : s.wheels()) {
            assertTrue(w.tractionImpulse() <= w.gripLimit() + 1e-6);
          }
        }

        // 前轴转矩受限，后轴滑动。前轮反射质量合计 2 kg，后轴卸载量为 m·a·h / 轴距。
        double expected = (2 * 6 / .05 + grip * 50 * 9.81 / 2) / (52 + grip * 50 * .2 / .6);

        assertEquals(expected, peak, expected * .02);
        assertTrue(distance > lastDistance);

        lastDistance = distance;
        System.out.printf(
            "brake %.4f mu %.2f a %.4f expected %.4f distance %.5f%n",
            dt, grip, peak, expected, distance);

        assertTrue(car.state().fieldVelocity().vx() < 0);
      }
    }
  }

  private static double impact(double dt, double offset, boolean reversed) {
    try (var arena = new MujocoWorld(dt)) {
      var config = spec(0, .2, WHEELS);
      var side = new Pose(1.6, offset, 0);
      SwerveChassis a, b;

      if (reversed) {
        b = arena.car("b", config, side);
        a = arena.car("a", config, ORIGIN, new Velocity(2, 0, 0));
      } else {
        a = arena.car("a", config, ORIGIN, new Velocity(2, 0, 0));
        b = arena.car("b", config, side);
      }

      int hits = 0;
      double impulse = 0;

      for (int i = 0; i < Math.round(1 / dt); i++) {
        for (var event : arena.step()) {
          if (event.phase() == Phase.BEGIN) {
            hits++;
          }

          assertTrue(event.involves("b"));
          assertEquals(arena.time(), event.time());

          impulse += event.normalImpulse();
        }
      }

      var u = a.state().spatial().centerVelocity();
      var v = b.state().spatial().centerVelocity();

      assertTrue(hits > 0);
      assertEquals(2, u.x() + v.x(), .02);
      assertEquals(0, u.y() + v.y(), .02);

      if (offset == 0) {
        assertEquals(1, hits);
        assertEquals(50, impulse, .5);
        assertEquals(1, u.x(), .02);
        assertEquals(1, v.x(), .02);
        assertTrue(energy(a.state().fieldVelocity()) + energy(b.state().fieldVelocity()) <= 100.1);
      }

      return a.state().fieldVelocity().omega();
    }
  }

  private static double energy(Velocity v) {
    return 25 * (v.vx() * v.vx() + v.vy() * v.vy()) + 4 * v.omega() * v.omega();
  }

  private static double split(double dt, double side) {
    var wheels =
        WHEELS.stream()
            .map(w -> new Wheel(w.x(), w.y(), Math.clamp(.55 + side * w.y() * 3, .1, 1)))
            .toList();
    return run(dt, .25, spec(1, .2, wheels), 5).pose().yaw();
  }

  @Test
  void momentumMirrorAndWheelOrder() {
    double dt = .001;
    impact(dt, 0, false);
    impact(dt, 0, true);
    double spin = impact(dt, .55, false);

    assertTrue(Math.abs(spin) > .01);
    assertEquals(-spin, impact(dt, -.55, false), .002);
    assertEquals(spin, impact(dt, .55, true), .002);

    double turn = split(dt, 1);

    assertTrue(Math.abs(turn) > .001);
    assertEquals(-turn, split(dt, -1), .001);
  }

  @Test
  void wallStopsCarAndLeavesWheelsFree() {
    double dt = .001;

    try (var world = new MujocoWorld(dt)) {
      world.box("wall", new Pose(1.55, 0, 0), .1, 5);
      var car = world.car("moving", spec(.4, .2, WHEELS), ORIGIN);
      drive(car, 3);
      boolean contact = false;

      for (int i = 0; i < Math.round(1.1 / dt); i++) {
        contact |= !world.step().isEmpty();
        assertTrue(car.state().pose().x() < 1.07);
      }

      assertTrue(contact);
      assertEquals(1.05, car.state().pose().x(), .01);
      assertTrue(Math.abs(car.state().wheels().getFirst().longitudinalSlip()) > 1);

      drive(car, -6);
      boolean ended = false;

      for (int i = 0; i < Math.round(1.4 / dt); i++) {
        ended |= world.step().stream().anyMatch(e -> e.phase() == Phase.END);
      }

      assertTrue(ended);
      assertTrue(car.state().robotVelocity().vx() < -.5);
      assertTrue(car.state().pose().x() < .7);
    }
  }

  @Tag("world")
  @Test
  void geometryAndContinuousRotation() {
    assertThrows(IllegalArgumentException.class, () -> new MujocoWorld(Double.NaN));
    assertThrows(IllegalArgumentException.class, () -> spec(-1, .2, WHEELS));
    assertThrows(IllegalArgumentException.class, () -> spec(1, .2, List.of()));
    assertThrows(IllegalArgumentException.class, () -> new Input(0, Double.NaN));

    try (var arena = new MujocoWorld(.001)) {
      arena.disk("post", new Point(.7, 0), .1);
      assertThrows(
          IllegalArgumentException.class,
          () -> arena.car("corner", spec(1, .2, WHEELS), new Pose(0, 0, Math.PI / 4)));

      var car = arena.car("ok", spec(1, .2, WHEELS), ORIGIN);

      assertThrows(
          IllegalArgumentException.class, () -> arena.car("bad", spec(1, .2, WHEELS), ORIGIN));
      assertThrows(IllegalArgumentException.class, () -> car.drive(List.of()));

      arena.step();
      assertThrows(IllegalStateException.class, () -> arena.box("late", ORIGIN, 1, 1));
    }

    try (var arena = new MujocoWorld(.001)) {
      var car = arena.car("spin", spec(0, .2, WHEELS), new Pose(0, 0, 3), new Velocity(0, 0, 7));

      for (int i = 0; i < 2000; i++) {
        arena.step();
      }

      assertEquals(17, car.state().pose().yaw(), 1e-8);
    }
  }

  // 从同一高度水平驶入。碰到保险杠上沿和下沿产生方向相反的俯仰冲量。
  private static double bar(double bottom) {
    try (var world = new MujocoWorld(.001)) {
      world.box("crossbar", new Pose(1.55, 0, 0), .1, 3, bottom, .018);
      var car = world.car("car", spec(0, .2, WHEELS), ORIGIN, new Velocity(2, 0, 0));

      for (int i = 0; i < 1000; i++) {
        if (!world.step().isEmpty()) {
          return car.state().spatial().angularVelocity().y();
        }
      }

      assertTrue(car.state().pose().x() > 1.9);

      return 0;
    }
  }

  @Tag("world")
  @Test
  void heightChangesTheContactMoment() {
    double low = bar(.14), high = bar(.23);

    assertTrue(low * high < 0);
    assertEquals(0, bar(.4));
  }

  @Tag("world")
  @Test
  void closedArenaCannotTickOrMoveItsCar() {
    var world = new MujocoWorld(.001);
    var car = world.car("car", spec(1, .2, WHEELS), ORIGIN);

    world.step();
    var end = car.state();
    world.close();
    world.close();

    assertThrows(IllegalStateException.class, world::step);
    assertSame(end, car.state());
  }

  @Test
  void lateTicksRetainFractionsAndAccountForDroppedSteps() {
    var clock = new StepClock(.0025, 8);

    assertEquals(0, clock.advance(.0009));
    assertEquals(2, clock.advance(.0041));
    assertEquals(8, clock.advance(.028));
    assertEquals(.0075, clock.droppedSeconds(), 1e-12);
    assertEquals(.0005, clock.pendingSeconds(), 1e-12);
    assertEquals(1, clock.advance(.002));
    assertThrows(IllegalArgumentException.class, () -> clock.advance(-.01));
    assertThrows(IllegalArgumentException.class, () -> clock.advance(Double.NaN));
  }
}
