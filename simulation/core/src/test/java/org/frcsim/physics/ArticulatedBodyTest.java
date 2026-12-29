// 用独立滑轨和质量夹具验证 JNI 绑定、传动、支撑和碰撞。
// 对照车不装额外机构，交换两车次序后重复同一输入。
package org.frcsim.physics;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.frcsim.physics.BodySpec.Inertia;
import org.frcsim.physics.BodySpec.Shape;
import org.frcsim.physics.JointSpec.Axis;
import org.frcsim.physics.JointSpec.Kind;
import org.frcsim.physics.Mujoco.Binding;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.SwerveChassis.Input;
import org.frcsim.physics.SwerveChassis.WheelState;
import org.frcsim.swerve.ChassisSpec;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class ArticulatedBodyTest {
  private static final double G = 9.81;
  private static final Inertia BASE = Inertia.box(38.8, new Vector3(0, 0, .2), .75, .72, .3);

  private static BodySpec lift(double q) {
    var top =
        new BodySpec(
            "top",
            Vector3.ZERO,
            new JointSpec(Kind.SLIDE, Axis.Z, 0, .7, q, 0, 0, "rail"),
            Inertia.box(6, new Vector3(0, 0, .2), .2, .2, .2),
            List.of(),
            List.of());
    return new BodySpec(
        "rail",
        Vector3.ZERO,
        new JointSpec(Kind.SLIDE, Axis.Z, 0, .7, q, 0, 0, ""),
        Inertia.box(4, new Vector3(0, 0, .2), .2, .2, .2),
        List.of(),
        List.of(top));
  }

  private static ChassisSpec fixture(double q) {
    var s = new RampRig().spec();
    return s.assemble(s.bumper(), s.guards(), BodySpec.base(BASE, List.of(), List.of(lift(q))));
  }

  @ParameterizedTest
  @ValueSource(booleans = {false, true})
  void mixedWorld(boolean bareFirst) {
    try (var world = new MujocoWorld(.001)) {
      var bare = new RampRig().spec();
      var test = fixture(.1);
      var otherPose = new Pose(3, 0, 0);
      SwerveChassis other = null;
      if (bareFirst) {
        other = world.car("other", bare, otherPose);
      }
      var car = world.car("lift", test, RampRig.ORIGIN);
      if (!bareFirst) {
        other = world.car("other", bare, otherPose);
      }
      var stage = car.axis("rail");
      var top = car.axis("top");
      assertThrows(IllegalArgumentException.class, () -> top.apply(1));
      assertThrows(IllegalArgumentException.class, () -> car.axis("missing"));
      assertThrows(IllegalArgumentException.class, () -> stage.apply(Double.NaN));
      assertEquals(.1, stage.read().position(), 1e-9);
      // 重力广义力 (4 + 2×6)g，广义质量为 4 + 4×6。多给 28 N，应得到约 1 m/s²。
      stage.apply(16 * G + 28);
      for (int i = 0; i < 300; i++) {
        world.step();
      }
      assertEquals(.30, stage.read().velocity(), .01);
      assertEquals(.145, stage.read().position(), .002);
      assertEquals(stage.read().position(), top.read().position(), .0001);
      var load = car.state().wheels().stream().mapToDouble(WheelState::normalNewtons).sum();
      assertEquals(50 * G + 16, load, 1);
      assertEquals(0, other.state().fieldVelocity().vx(), 1e-8);
      other.drive(Collections.nCopies(4, new Input(1, 0)));
      for (int i = 0; i < 100; i++) {
        world.step();
      }
      assertTrue(other.state().fieldVelocity().vx() > .1);
      assertEquals(0, car.state().fieldVelocity().vx(), .001);
      world.close();
      assertThrows(IllegalStateException.class, () -> stage.apply(1));
    }
  }

  @Test
  void invalidTreeAndNativeMismatchesAreRejected() {
    var s = new RampRig().spec();
    assertThrows(IllegalArgumentException.class, () -> fixture(.8));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            s.assemble(
                s.bumper(),
                s.guards(),
                BodySpec.base(BASE, List.of(), List.of(lift(.1), lift(.1)))));
    var layout = new Mjcf();
    layout.car(0, fixture(.1), RampRig.ORIGIN, 0, 0, 0);
    var xml = layout.xml(.001);
    var rail = lift(.1);
    var leader = new Binding(0, "v0_rail", "v0", rail.joint());
    var follower = new Binding(0, "v0_top", "v0_rail", rail.children().getFirst().joint());
    for (var bad :
        List.of(
            leader,
            new Binding(0, "v0_top", "v0", follower.joint()),
            new Binding(0, "v0_top", "v0_rail", rail.joint()))) {
      try (var world = new Mujoco(xml)) {
        assertThrows(
            IllegalStateException.class, () -> world.bind(new double[3], List.of(leader, bad)));
      }
    }
    try (var world =
        new Mujoco(xml.replace("joint='v0_rail' gear='1'", "joint='v0_rail' gear='2'"))) {
      assertThrows(
          IllegalStateException.class, () -> world.bind(new double[3], List.of(leader, follower)));
    }
    try (var world = new Mujoco(xml)) {
      world.bind(new double[3], List.of(leader, follower));
      assertEquals(.1, world.position(1));
    }
  }

  @Test
  void selfContactDoesNotCountAsExternalHit() {
    var s = new RampRig().spec();
    var stop = new Shape("stop", new Vector3(0, 0, .55), new Vector3(.1, .1, .1), List.of());
    var pad = new Shape("pad", new Vector3(0, 0, .2), new Vector3(.1, .1, .1), List.of("stop"));
    var slider =
        new BodySpec(
            "pusher",
            Vector3.ZERO,
            lift(.2).joint(),
            Inertia.box(1, Vector3.ZERO, .1, .1, .1),
            List.of(pad),
            List.of());
    var spec =
        s.assemble(s.bumper(), s.guards(), BodySpec.base(BASE, List.of(stop), List.of(slider)));
    try (var world = new MujocoWorld(.001)) {
      var car = world.car("press", spec, RampRig.ORIGIN);
      car.axis("pusher").apply(14);
      for (int i = 0; i < 500; i++) {
        assertTrue(world.step().isEmpty());
      }
      assertEquals(.25, car.axis("pusher").read().position(), .001);
      assertTrue(
          car.state().partContacts().stream()
              .anyMatch(
                  h ->
                      List.of(h.first(), h.second()).containsAll(List.of("pad", "stop"))
                          && h.impulse() > 0));
    }
  }

  @Test
  void excessContactsCannotSilentlyTruncate() {
    var s = new RampRig().spec();
    // 一排小脚同时落地，每个脚最多有四个接触点。
    var pads = new ArrayList<Shape>();
    for (int i = 0; i < 100; i++) {
      pads.add(
          new Shape(
              "pad_" + i,
              new Vector3(.04 * (i / 10 - 5), .04 * (i % 10 - 5), .05),
              new Vector3(.01, .01, .1),
              List.of()));
    }
    var spec = s.assemble(s.bumper(), s.guards(), BodySpec.base(BASE, pads, List.of(lift(.1))));
    try (var world = new MujocoWorld(.001)) {
      world.car("pads", spec, RampRig.ORIGIN);
      world.start();
      var ex =
          assertThrows(
              IllegalStateException.class,
              () -> {
                for (int i = 0; i < 20; i++) {
                  world.step();
                }
              });
      assertTrue(ex.getMessage().contains("Too many contacts"), ex::getMessage);
    }
  }

  @ParameterizedTest
  @ValueSource(doubles = {.001, .0005})
  void beyondSupportTipsOntoTheUpperFrame(double dt) {
    var s = new RampRig().spec();
    // 故意让合成配重越过前轮轴线。杆顶碰地才算翻倒，单次后轮失载不算。
    var top = new Shape("roof", new Vector3(.37, 0, 1.1), new Vector3(.08, .6, .08), List.of());
    var heavy = Inertia.box(60, new Vector3(.64, 0, .93), .55, .55, .5);
    var spec = s.assemble(s.bumper(), s.guards(), BodySpec.base(heavy, List.of(top), List.of()));
    try (var world = new MujocoWorld(dt)) {
      var car = world.car("tip", spec, RampRig.ORIGIN);
      boolean roofHit = false;
      double vertical = 1;
      for (int i = 0; i < Math.round(1.1 / dt); i++) {
        world.step();
        var q = car.state().attitude();
        vertical = Math.min(vertical, 1 - 2 * (q.x() * q.x() + q.y() * q.y()));
        for (var hit : car.state().spatial().contacts()) {
          if (spec.partNames().get(hit.part()).equals("roof") && hit.normalImpulse() > 0) {
            roofHit = true;
          }
        }
      }
      System.out.printf("tip dt %.4f up.z %.4f roof %b%n", dt, vertical, roofHit);
      assertTrue(roofHit && vertical < .15);
      assertFalse(car.state().spatial().firstFault().isBlank());
    }
  }
}
