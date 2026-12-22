// 对照解析加速、轮轴自转、摩擦上限和碰撞守恒检查物理模型。
// 所有题目使用独立场地与固定物理时钟，不依赖厂商设备或验收器。
package org.frcsim;

import static org.junit.jupiter.api.Assertions.*;

import java.util.Collections;
import java.util.List;
import org.frcsim.Arena.Phase;
import org.frcsim.Arena.Point;
import org.frcsim.Arena.Pose;
import org.frcsim.Arena.Velocity;
import org.frcsim.ChassisSpec.Wheel;
import org.frcsim.SwerveChassis.Input;
import org.frcsim.SwerveChassis.State;
import org.frcsim.physics.StepClock;
import org.frcsim.power.Battery;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class ArenaTest {
  private static final Pose ORIGIN = new Pose(0, 0, 0);
  private static final List<Wheel> WHEELS =
      List.of(
          new Wheel(.3, .3, .25),
          new Wheel(.3, -.3, .25),
          new Wheel(-.3, .3, .25),
          new Wheel(-.3, -.3, .25));

  private static ChassisSpec car(double friction, List<Wheel> wheels) {
    return new ChassisSpec(50, 8, .9, .9, .05, .0025, friction, 0, .3, 0, wheels);
  }

  private State accelerate(double dt, double friction, double duration, List<Wheel> wheels) {
    var world = new Arena(dt);
    var vehicle = world.car("drive", car(friction, wheels), ORIGIN);
    vehicle.drive(Collections.nCopies(4, new Input(0, 1.35)));
    for (int n = 0; n < Math.round(duration / dt); n++) {
      assertTrue(world.step().isEmpty());
      for (var wheel : vehicle.state().wheels()) {
        assertTrue(wheel.tractionImpulse() <= wheel.gripLimit() + 1e-6);
        assertEquals(wheel.normalNewtons() * friction * dt, wheel.gripLimit(), 1e-9);
      }
    }
    return vehicle.state();
  }

  @Test
  void secondCarOnlyReceivesLimitedWheelTorqueFromItsOwnBattery() {
    double dt = .0025;
    var arena = new Arena(dt);
    var spec = car(1, WHEELS);
    var opponent = arena.car("other", spec, ORIGIN);
    var parked = arena.car("parked", spec, new Pose(-2, 0, 0));
    var drive = new DefenderDrive(opponent, spec, Battery.Spec.agm(.015));
    assertThrows(IllegalArgumentException.class, () -> drive.drive(dt, true, Double.NaN, 0));
    double peak = 0;
    for (int i = 0; i < 1000; i++) {
      var out = drive.drive(dt, true, 6, 8);
      assertEquals(3, Math.hypot(out.requestX(), out.requestY()), 1e-9);
      assertTrue(out.acceleration() <= 3 + 1e-9);
      assertTrue(Math.abs(out.wheelTorqueNm()) <= 3 * 50 * .05 / 4 + 1e-9);
      peak = Math.max(peak, out.supply().amps());
      arena.step();
      var v = opponent.state().fieldVelocity();
      assertTrue(Math.hypot(v.vx(), v.vy()) < 3.001);
    }
    var moving = opponent.state();
    assertEquals(1.8, moving.fieldVelocity().vx(), .05);
    assertEquals(2.4, moving.fieldVelocity().vy(), .05);
    assertTrue(peak > 20);
    var off = drive.drive(dt, false, 10, -3);
    assertEquals(0, off.wheelTorqueNm());
    assertEquals(0, off.acceleration());
    assertEquals(5, off.supply().amps());
    assertTrue(off.supply().charge() < 1);
    arena.step();
    assertTrue(opponent.state().pose().y() > moving.pose().y());
    assertEquals(-2, parked.state().pose().x(), 1e-9);
  }

  @ParameterizedTest
  @ValueSource(doubles = {.0025, .00125})
  void rollingAndSaturatedTires(double dt) {
    for (var order : List.of(WHEELS, WHEELS.reversed())) {
      var rolling = accelerate(dt, 1, 1, order);
      assertEquals(rolling, accelerate(dt, 1, 1, order));
      assertEquals(2, rolling.robotVelocity().vx(), .02);
      assertEquals(1, rolling.pose().x(), .01);
      assertEquals(0, rolling.pose().y(), .005);
      assertEquals(0, rolling.pose().yaw(), Math.toRadians(.2));
      for (var wheel : rolling.wheels()) {
        assertEquals(40, wheel.radiansPerSecond(), .4);
        assertEquals(20, wheel.radians(), .2);
        assertEquals(0, wheel.longitudinalSlip(), .001);
      }
      var spinning = accelerate(dt, .1, .2, order);
      assertEquals(.1962, spinning.fieldVelocity().vx(), .003924);
      for (var wheel : spinning.wheels()) {
        assertEquals(2.9475, wheel.radiansPerSecond() * .05, .059);
        assertTrue(wheel.longitudinalSlip() > 2.6);
      }
    }
  }

  @ParameterizedTest
  @ValueSource(doubles = {.0025, .00125})
  void equalMassImpactConservesMomentum(double dt) {
    var arena = new Arena(dt);
    var first = arena.car("a", car(0, WHEELS), ORIGIN, new Velocity(2, 0, 0));
    var second = arena.car("b", car(0, WHEELS), new Pose(1.6, 0, 0));
    double impulse = 0;
    int hits = 0;
    for (int i = 0; i < Math.round(1 / dt); i++) {
      for (var contact : arena.step()) {
        if (contact.phase() == Phase.BEGIN) hits++;
        assertTrue(contact.involves("b"));
        assertEquals(arena.time(), contact.time());
        impulse += contact.normalImpulse();
      }
    }
    assertEquals(1, hits);
    assertEquals(50, impulse, .5);
    var a = first.state().fieldVelocity();
    var b = second.state().fieldVelocity();
    assertEquals(1, a.vx(), .02);
    assertEquals(1, b.vx(), .02);
    assertEquals(2, a.vx() + b.vx(), .02);
    assertTrue(energy(a) + energy(b) <= 100.1);
  }

  private static double energy(Velocity velocity) {
    return 25 * (velocity.vx() * velocity.vx() + velocity.vy() * velocity.vy())
        + 4 * velocity.omega() * velocity.omega();
  }

  private double impact(double dt, double offset) {
    var arena = new Arena(dt);
    var first = arena.car("a", car(0, WHEELS), ORIGIN, new Velocity(2, 0, 0));
    arena.car("b", car(0, WHEELS), new Pose(1.6, offset, 0));
    for (int i = 0; i < Math.round(.5 / dt); i++) arena.step();
    return first.state().fieldVelocity().omega();
  }

  private double splitGrip(double dt, int side) {
    var arena = new Arena(dt, (x, y) -> Math.max(.1, Math.min(1, .55 + side * y * 3)));
    var vehicle = arena.car("swerve", car(1, WHEELS), ORIGIN);
    vehicle.drive(Collections.nCopies(4, new Input(0, 5)));
    for (int n = 0; n < Math.round(.25 / dt); n++) arena.step();
    return vehicle.state().pose().yaw();
  }

  @ParameterizedTest
  @ValueSource(doubles = {.0025, .00125})
  void mirrorReversesSpin(double dt) {
    double impact = impact(dt, .55);
    assertTrue(Math.abs(impact) > .01);
    assertEquals(-impact, impact(dt, -.55), .002);
    double turn = splitGrip(dt, 1);
    assertTrue(Math.abs(turn) > .001);
    assertEquals(-turn, splitGrip(dt, -1), .001);
  }

  @ParameterizedTest
  @ValueSource(doubles = {.0025, .00125})
  void wallStopsBodyButNotWheels(double dt) {
    var arena = new Arena(dt);
    arena.box("wall", new Pose(1.55, 0, 0), .1, 5);
    var vehicle = arena.car("moving", car(.4, WHEELS), ORIGIN);
    for (int n = 0; n < 50; n++) arena.step();
    assertEquals(ORIGIN, vehicle.state().pose());
    vehicle.drive(Collections.nCopies(4, new Input(0, 3)));
    boolean contact = false;
    for (int n = 0; n < Math.round(1.1 / dt); n++) {
      contact |= !arena.step().isEmpty();
      assertTrue(vehicle.state().pose().x() < 1.07);
    }
    assertTrue(contact);
    assertEquals(1.05, vehicle.state().pose().x(), .01);
    assertTrue(vehicle.state().wheels().getFirst().longitudinalSlip() > 1);
    vehicle.drive(Collections.nCopies(4, new Input(0, -6)));
    boolean ended = false;
    for (int n = 0; n < Math.round(1.4 / dt); n++) {
      ended |= arena.step().stream().anyMatch(e -> e.phase() == Phase.END);
    }
    assertTrue(ended);
    assertTrue(vehicle.state().robotVelocity().vx() < -.5);
    assertTrue(vehicle.state().pose().x() < .7);
  }

  @Test
  void loadAndYawAreIndependentOfRobotYear() {
    var wheels =
        List.of(new Wheel(.3, .3, 0), new Wheel(.3, -.3, .5), WHEELS.get(2), WHEELS.get(3));
    var state = accelerate(.0025, 1, .2, wheels);
    assertEquals(0, state.wheels().getFirst().tractionImpulse());
    var arena = new Arena(.0025);
    var rotating = arena.car("a", car(0, WHEELS), new Pose(0, 0, 3), new Velocity(0, 0, 7));
    for (int i = 0; i < 800; i++) arena.step();
    assertEquals(17, rotating.state().pose().yaw(), 1e-8);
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

  @Test
  void rejectsInvalidSetupAndOverlaps() {
    assertThrows(IllegalArgumentException.class, () -> new Arena(Double.NaN));
    assertThrows(IllegalArgumentException.class, () -> car(-1, WHEELS));
    assertThrows(IllegalArgumentException.class, () -> car(1, List.of()));
    assertThrows(IllegalArgumentException.class, () -> new Input(Double.NaN, 1));
    var arena = new Arena(.0025);
    arena.disk("post", new Point(.7, 0), .1);
    assertThrows(
        IllegalArgumentException.class,
        () -> arena.car("cut", car(1, WHEELS), new Pose(0, 0, Math.PI / 4)));
    var car = arena.car("valid", car(1, WHEELS), ORIGIN);
    assertThrows(IllegalArgumentException.class, () -> arena.car("bad", car(1, WHEELS), ORIGIN));
    assertThrows(IllegalArgumentException.class, () -> car.drive(List.of()));
    arena.step();
    assertThrows(IllegalStateException.class, () -> arena.box("after", ORIGIN, 1, 1));
  }
}
