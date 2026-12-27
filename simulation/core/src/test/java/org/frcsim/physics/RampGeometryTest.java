// 固定假设姿态，直接查询编译后的 MuJoCo 几何。负间隙仅说明这一摆法会干涉。
// 试验用车与场内车辆使用同一个模型构造器，没有运行时改位姿的入口。
package org.frcsim.physics;

import static org.frcsim.physics.RampRig.*;
import static org.junit.jupiter.api.Assertions.*;

import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.swerve.ChassisSpec.Part;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

class RampGeometryTest {
  private static Mujoco place(RampRig rig, Pose center, double height, double pitch, Ramp ramp) {
    var mjcf = new Mjcf();
    mjcf.ramp("ridge", ramp);
    mjcf.car(0, rig.spec(), center, height + rig.wear - rig.height, pitch, 0);
    var world = new Mujoco(mjcf.xml(STEP));
    world.bind(new double[3]);

    return world;
  }

  static Mujoco level(RampRig rig, double rise) {
    return place(rig, ORIGIN, rise + rig.height, 0, BUMP);
  }

  private static double gap(Mujoco world, String part) {
    return world.gap(world.geometry("v0_" + part));
  }

  @Tag("world")
  @Test
  void lipSideCornerAndRotatedSurface() {
    var rig = new RampRig();
    assertEquals(.008621, 2 * BUMP.halfCrest(), 1e-6);

    var foot = new Pose(-.56388 - .036525 - AXLE, 0, 0);

    try (var world = place(rig, foot, rig.height, 0, BUMP)) {
      int count = world.prepare();
      boolean onLip = false;

      for (int k = 0; k < count * Mujoco.TIRE; k += Mujoco.TIRE) {
        if (world.tires.get(k) == 0) {
          onLip = true;
        }
      }

      assertTrue(onLip);
      assertEquals(0, gap(world, "w0"), 1e-6);
    }

    for (int sign : new int[] {1, -1}) {
      var side = new Pose(-AXLE, sign * (.8 + RADIUS + AXLE), 0);
      int i = 0;

      if (sign > 0) {
        i = 1;
      }

      try (var world = place(rig, side, TOP + rig.height, 0, BUMP)) {
        assertEquals((Math.sqrt(2) - 1) * RADIUS, gap(world, "w" + i), 1e-5);
      }

      var at = new Pose(2, 3, Math.PI / 2);

      try (var world = place(rig, at, .087627784 + rig.height, 0, ramp(at))) {
        for (int j = 0; j < 4; j++) {
          assertEquals(0, gap(world, "w" + j), 1e-5);
        }
      }
    }
  }

  @Tag("world")
  @Test
  void invalidShapeDoesNotEnterWorld() {
    assertThrows(IllegalArgumentException.class, () -> new Ramp(ORIGIN, 1, 1, .03, .02, ANGLE));
    assertThrows(IllegalArgumentException.class, () -> new Ramp(ORIGIN, 1, 1, -.01, .02, ANGLE));
    assertThrows(IllegalArgumentException.class, () -> new Ramp(ORIGIN, 1, 1, 0, .2, ANGLE));
    assertThrows(IllegalArgumentException.class, () -> new Ramp(ORIGIN, 1, 1, 0, .1, Math.PI / 2));
    assertThrows(
        IllegalArgumentException.class, () -> new Ramp(ORIGIN, 1, Double.NaN, 0, .1, ANGLE));

    var rig = new RampRig();
    rig.extras.add(new Part("Board", 0, 0, .3, .3, .002, .01));
    rig.wear = .004;

    assertThrows(IllegalArgumentException.class, rig::spec);
  }

  @Tag("world")
  @ParameterizedTest
  @CsvSource({"69.85,0,-7.95", "80,0,2.20", "80,4,-1.94"})
  void centeredClearance(double mm, double wear, double expectedMm) {
    var rig = new RampRig();
    rig.beam = mm / 1000;
    rig.wear = wear / 1000;

    for (double scale : new double[] {1, .8}) {
      rig.friction = 1.2 * scale;

      // 新轮居中时，车身比平地高 0.087627784 m，等于轮心正下方的坡高加上 R / cos(坡角) − R。
      // 磨损量 wear 沿坡面法线量取，换算成竖直降幅要除以 cos(坡角)。
      try (var world = level(rig, .087627784 - rig.wear / Math.cos(ANGLE))) {
        for (int i = 0; i < 4; i++) {
          assertEquals(0, gap(world, "w" + i), 1e-5);
        }

        assertEquals(expectedMm, 1000 * gap(world, "p0"), .05);
        assertEquals(
            13.63 - wear / Math.cos(ANGLE), 1000 * gap(world, "p4") / Math.cos(ANGLE), .05);
      }
    }
  }

  @Tag("world")
  @Test
  void supportedByTwoRailsWhileAllFourWheelsSpin() {
    var rig = new RampRig();
    rig.beam = .04445;

    try (var world = level(rig, TOP - rig.beam)) {
      for (int i = 0; i < 4; i++) {
        assertEquals(.03222, gap(world, "w" + i), .0001);
      }

      assertEquals(0, gap(world, "p0"), 1e-5);
      assertEquals(0, gap(world, "p2"), 1e-5);

      for (int step = 0; step < 1100; step++) {
        double torque = 1;

        if (step >= 500) {
          torque = -1;
        }

        for (int i = 0; i < 4; i++) {
          world.torque(i, torque, 0);
        }

        int count = world.prepare();

        for (int j = 0; j < count; j++) {
          assertEquals(-1, world.tires.get(j * Mujoco.TIRE));
        }

        world.step();
        world.sample();

        if (step == 499) {
          assertTrue(world.car(0).get(23) > 0);
        }

        if (step < 100) {
          continue;
        }

        double force = 0;

        for (int k = 0; k < count * Mujoco.CONTACT; k += Mujoco.CONTACT) {
          int a = (int) world.contacts.get(k);
          int b = (int) world.contacts.get(k + 1);
          int part = a;

          if (a == world.geometry("ridge")) {
            part = b;
          }

          assertTrue(part == world.geometry("v0_p0") || part == world.geometry("v0_p2"));

          force += world.contacts.get(k + 9);
        }

        assertEquals(9.81 * rig.spec().massKg(), force, 1);
        assertEquals(0, world.car(0).get(13), .001);
      }

      assertTrue(world.car(0).get(23) < 0);
    }
  }

  @Tag("world")
  @ParameterizedTest
  @CsvSource({"false,0,-1.73", "true,0,-1.56"})
  void innerPlateAtCrest(boolean chamfer, double wear, double expectedMm) {
    var rig = new RampRig();
    rig.chamfer = chamfer;
    rig.wear = wear / 1000;

    for (int sign : new int[] {1, -1}) {
      double pitch = -sign * Math.asin(.2041 * Math.tan(ANGLE) / AXLE);
      double z =
          LIP
              + (.56388 - AXLE * Math.cos(pitch)) * Math.tan(ANGLE)
              + (RADIUS - rig.wear) / Math.cos(ANGLE);
      double x = -sign * .2041 + (rig.height - RADIUS) * Math.sin(pitch);
      double height = z + (rig.height - RADIUS) * Math.cos(pitch);

      try (var world = place(rig, new Pose(x, 0, 0), height, pitch, BUMP)) {
        for (int j = 0; j < 4; j++) {
          assertEquals(0, gap(world, "w" + j), 1e-5);
        }

        int count = 0;

        for (var part : rig.spec().underbody().parts()) {
          double distance = gap(world, "p" + rig.spec().underbody().parts().indexOf(part));

          if (distance >= 0) {
            continue;
          }

          assertTrue(part.name().startsWith("Side" + sign + ":"));
          assertEquals(expectedMm, 1000 * distance / Math.cos(pitch), .15);

          count++;
        }

        assertEquals(2, count);
      }
    }
  }

  @Tag("world")
  @Test
  void diagonalClearanceUsesClosestPoints() {
    var rig = new RampRig();
    rig.extras.add(new Part("edge", 0, .88, .3, .1, TOP + .04, .02));

    try (var world = level(rig, 0)) {
      assertEquals(.05, gap(world, "p12"), 1e-5);
    }
  }
}
