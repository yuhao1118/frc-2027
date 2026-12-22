// 将静态干涉、轮子卸载、擦底通过和持续托底分开核对。
// 同一组轮端输入只改变几何或摩擦，另给外力验证车底接触可以自然解除。
package org.frcsim.physics;

import static org.frcsim.physics.RampRig.*;
import static org.junit.jupiter.api.Assertions.*;

import org.frcsim.physics.ChassisSpec.Part;
import org.frcsim.physics.MujocoWorld.Pose;
import org.junit.jupiter.api.Test;

class UnderbodyTest {
  private static final Pose START = new Pose(-3.5, 0, 0);

  private record Result(
      String first,
      double x,
      double loaded,
      double empty,
      double contactX,
      double contactY,
      double roll,
      double extraLoad,
      double extraY) {}

  private Result trial(RampRig rig, double speed, double y, double yaw) {
    try (var a = arena(STEP)) {
      var spec = rig.spec();
      var hardware = spec.contactParts();
      var car = a.car("A", spec, new Pose(START.x(), y, yaw));
      var first = "";
      double loaded = 0;
      double empty = 0;
      double contactX = 0;
      double contactY = 0;
      double tilt = 0;
      double extraLoad = 0;
      double extraY = 0;
      for (int i = 0; i < (5.5 / speed + 1.4) / STEP; i++) {
        var s = run(a, car, speed);
        var m = s.spatial();
        if (Math.abs(m.roll()) > Math.abs(tilt)) tilt = m.roll();
        double load = m.parts().stream().mapToDouble(p -> p.upwardImpulse()).sum();
        for (var hit : m.contacts()) {
          String name = hardware.get(hit.part()).name();
          double mu = rig.skid;
          if (name.equals("Bumper")) mu = Math.max(.45, spec.bumperFriction());
          assertTrue(
              hit.tangentImpulse() <= hit.normalImpulse() * mu + 1e-6,
              name + " " + hit + " mu=" + mu);
          if (!rig.extras.isEmpty() && name.equals(rig.extras.getFirst().name())) {
            extraLoad += hit.normalImpulse();
            extraY = hit.point().y();
          }
          if (first.isEmpty() && hit.normalImpulse() > 1e-6) {
            first = name;
            // 手算题以两轮轴的中点为基准。机身原点比它低一个标称半径。
            contactX = s.pose().x() + RADIUS * Math.sin(m.pitch());
            contactY = hit.point().y();
          }
        }
        if (load > .3 * spec.massKg() * 9.81 * STEP) {
          loaded += STEP;
          if (s.groundedMask() == 0) {
            empty += STEP;
            assertFalse(airborne(s));
          }
        }
        if (s.pose().x() > 1.4) break;
      }
      var result =
          new Result(
              first,
              car.state().pose().x(),
              loaded,
              empty,
              contactX,
              contactY,
              Math.toDegrees(tilt),
              extraLoad,
              extraY);
      System.out.printf(
          "beam %.5f v %.2f y %.2f yaw %.2f chamfer %b mu %.2f h %.2f first %s at %.4f %.4f x %.3f loaded %.3f empty %.3f tilt %.2f extra %.3f at y %.4f%n",
          rig.beam,
          speed,
          y,
          yaw,
          rig.chamfer,
          rig.skid,
          rig.height,
          first,
          contactX,
          contactY,
          result.x(),
          loaded,
          empty,
          result.roll(),
          extraLoad,
          extraY);
      return result;
    }
  }

  @Test
  void clearanceChangesOutcomeAndMomentumCanCarryTheSameFrameOver() {
    var rig = new RampRig();
    var high = trial(rig, .70, 0, 0);
    assertTrue(high.x() > 1.4 && high.first().startsWith("Side1"));
    assertTrue(high.contactX() < -.2041);
    rig.beam = .06985;
    var middle = trial(rig, .70, 0, 0);
    assertTrue(middle.loaded() > high.loaded());
    rig.beam = .04445;
    var low = trial(rig, .70, 0, 0);
    assertTrue(low.x() < .25 && low.loaded() > .5);
    assertTrue(low.empty() > .5);
    var fast = trial(rig, 2.5, 0, 0);
    assertTrue(fast.x() > 1.4 && fast.loaded() > 0);
  }

  @Test
  void geometryAndAssumptionSensitivity() {
    var rig = new RampRig();
    for (boolean chamfer : new boolean[] {false, true}) {
      rig.chamfer = chamfer;
      var straight = trial(rig, .70, 0, 0);
      assertTrue(straight.first().startsWith("Side1"));
      assertTrue(straight.contactX() < -.2041);
      var edge = trial(rig, .70, -.65, 0);
      assertTrue(edge.roll() > 2 && !edge.first().isEmpty());
    }
    rig.chamfer = false;
    rig.beam = .04445;
    for (double friction : new double[] {0, .20, .40}) {
      rig.skid = friction;
      assertTrue(trial(rig, .70, 0, 0).loaded() > 0);
    }
    rig.skid = .2;
    for (double height : new double[] {.15, .30}) {
      rig.height = height;
      assertTrue(trial(rig, .70, 0, 0).loaded() > 0);
    }
    var skew = trial(new RampRig(), 1.2, -.38, .11);
    assertTrue(skew.x() > 1.4);
  }

  @Test
  void additionalHardwareBearsWeightAtItsOwnLocation() {
    var rig = new RampRig();
    rig.extras.add(new Part("Board", 0, 0, .40, .30, .0365125, .008));
    var plate = trial(rig, .45, 0, 0);
    // 正中四轮相切时只有腹板与坡脊干涉。驶入这个姿态前，前轮底板也可能先擦过坡口。
    var parts = rig.spec().underbody().parts();
    try (var query = RampGeometryTest.level(rig, .087627784)) {
      for (int i = 0; i < parts.size(); i++) {
        assertEquals(
            parts.get(i).name().equals("Board"), query.gap(query.geometry("v0_p" + i)) < 0);
      }
    }
    assertTrue(plate.extraLoad() > 1);
    assertTrue(plate.loaded() > .5 && plate.x() < .2 && Math.abs(plate.roll()) < .5);
    // 在已有动量下继续推可能滑脱。单列原来的较快试验，不能把慢推结果套到所有速度。
    for (double speed : new double[] {.50, .70, .86})
      assertTrue(trial(rig, speed, 0, 0).extraLoad() > 1);
    rig.extras.clear();
    rig.extras.add(new Part("Offset", 0, .26, .40, .08, .0365125, .008));
    var offset = trial(rig, .45, 0, 0);
    assertTrue(offset.extraLoad() > 1 && offset.extraY() > .20 && offset.roll() > 1);
    rig.extras.clear();
    rig.extras.add(new Part("Offset", 0, -.26, .40, .08, .0365125, .008));
    var mirror = trial(rig, .45, 0, 0);
    assertTrue(mirror.extraLoad() > 1 && mirror.extraY() < -.20 && mirror.roll() < -1);
    assertEquals(offset.roll(), -mirror.roll(), .1);
    rig.extras.clear();
    rig.extras.add(new Part("Back", .40, 0, .018, .72, .060, .018));
    var back = trial(rig, .45, 0, 0);
    assertEquals(0, back.extraLoad(), 1e-6);
    assertTrue(back.x() > 1.4);
  }

  @Test
  void stalledCarCanBePushedOffWithoutChangingItsPose() {
    var rig = new RampRig();
    rig.beam = .04445;
    try (var a = arena(STEP)) {
      var car = a.car("A", rig.spec(), START);
      var pusher = a.car("B", new RampRig().spec(), new Pose(-5.25, 0, 0));
      boolean pushed = false;
      boolean restored = false;
      double stuck = 0;
      double airSpin = 0;
      double reverseSpin = 0;
      while (a.time() < 17) {
        double requested = .86;
        if (a.time() > 6.6 && a.time() < 7) requested = -.86;
        drive(car, requested);
        if (a.time() > 7.4) drive(pusher, 1.3);
        var events = a.step();
        var s = car.state();
        assertLoads(s);
        assertLoads(pusher.state());
        if (a.time() > 5.5 && a.time() < 6.6) {
          double support =
              s.spatial().parts().stream().mapToDouble(p -> p.upwardImpulse()).sum() / STEP;
          if (support > 135 && Math.abs(s.fieldVelocity().vx()) < .08) stuck += STEP;
          if (s.groundedMask() == 0)
            airSpin = Math.max(airSpin, Math.abs(s.wheels().getFirst().radiansPerSecond()));
        }
        if (requested < 0 && s.groundedMask() == 0) {
          reverseSpin = Math.min(reverseSpin, s.wheels().getFirst().radiansPerSecond());
          for (var wheel : s.wheels()) assertEquals(0, wheel.tractionImpulse(), 1e-6);
        }
        for (var c : events) {
          assertTrue(c.involves("A") && c.involves("B"));
          if (c.normalImpulse() > 1e-6) pushed = true;
        }
        if (pushed && s.pose().x() > 1.2 && s.groundedMask() == 15) {
          restored = true;
          break;
        }
      }
      System.out.printf(
          "push stuck %.3f maxSpin %.1f hit %b A %.3f B %.3f%n",
          stuck, airSpin, pushed, car.state().pose().x(), pusher.state().pose().x());
      assertTrue(stuck > .5 && airSpin > 10 && reverseSpin < -10);
      assertTrue(pushed && restored);
    }
  }
}
