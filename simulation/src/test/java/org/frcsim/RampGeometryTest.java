// 用手算的相切姿态独立核对轮缘、侧端面、脊线和车架。
// 负净空只表示假设姿态干涉。运动中能否通过由受力试验另判。
package org.frcsim;

import static org.frcsim.RampRig.*;
import static org.junit.jupiter.api.Assertions.*;

import org.frcsim.Arena.Pose;
import org.frcsim.ChassisSpec.Part;
import org.frcsim.Vector3.Axes;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

class RampGeometryTest {
  private static final Axes LEVEL = Axes.of(0, 0, 0);

  @Test
  void straightFacesMeetAtANarrowCrestWithFiniteVerticalEdges() {
    assertEquals(.008621, BUMP.crestLength(), 1e-6);
    var foot = BUMP.wheel(new Vector3(-.56388 - .036526, 0, RADIUS), RADIUS);
    assertEquals(0, foot.gap(), 1e-6);
    assertEquals(Ramp.LIP | Ramp.SLOPE, foot.faces());
    assertEquals(-.56388, foot.point().x(), 1e-9);
    assertTrue(foot.normal().x() < 0 && foot.normal().z() > 0);
    for (int sign : new int[] {-1, 1}) {
      var hub = new Vector3(0, sign * (.8 + RADIUS), RADIUS);
      var end = BUMP.wheel(hub, RADIUS);
      assertEquals(0, end.gap(), 1e-9);
      assertEquals(Ramp.SIDE, end.faces());
      assertEquals(sign, end.normal().y(), 1e-9);
      assertEquals(0, end.normal().z(), 1e-9);
      var corner = BUMP.wheel(new Vector3(0, sign * (.8 + RADIUS), TOP + RADIUS), RADIUS);
      assertEquals((Math.sqrt(2) - 1) * RADIUS, corner.gap(), 1e-9);
      assertEquals(Ramp.SIDE | Ramp.CREST, corner.faces());
      var rotated =
          ramp(new Pose(2, 3, Math.PI / 2))
              .wheel(new Vector3(2, 3 + sign * AXLE, .087627784 + RADIUS), RADIUS);
      assertEquals(0, rotated.gap(), 1e-8);
      assertEquals(sign * Math.sin(ANGLE), rotated.normal().y(), 1e-9);
    }
  }

  @Test
  void invalidShapeDoesNotEnterWorld() {
    assertThrows(IllegalArgumentException.class, () -> new Ramp(ORIGIN, 1, 1, .03, .02, ANGLE));
    assertThrows(IllegalArgumentException.class, () -> new Ramp(ORIGIN, 1, 1, -.01, .02, ANGLE));
    assertThrows(IllegalArgumentException.class, () -> new Ramp(ORIGIN, 1, 1, 0, .2, ANGLE));
    assertThrows(IllegalArgumentException.class, () -> new Ramp(ORIGIN, 1, 1, 0, .1, Math.PI / 2));
    assertThrows(
        IllegalArgumentException.class, () -> new Ramp(ORIGIN, 1, Double.NaN, 0, .1, ANGLE));
    assertThrows(
        IllegalArgumentException.class,
        () -> new Ramp(ORIGIN, Double.POSITIVE_INFINITY, 1, 0, .1, ANGLE));
    var trial = new RampRig();
    trial.extras.add(new Part("Board", 0, 0, .3, .3, .002, .01));
    trial.wear = .004;
    assertThrows(IllegalArgumentException.class, trial::spec);
  }

  @ParameterizedTest
  @CsvSource({"100,0,22.20", "69.85,0,-7.95", "44.45,0,-33.35", "80,0,2.20", "80,4,-1.94"})
  void centeredClearance(double mm, double wear, double expectedMm) {
    var trial = new RampRig();
    trial.beam = mm / 1000;
    trial.wear = wear / 1000;
    double z = .087627784 - trial.wear / Math.cos(ANGLE);
    var hub = new Vector3(AXLE, 0, z + RADIUS);
    assertEquals(0, BUMP.wheel(hub, RADIUS - trial.wear).gap(), 1e-8);
    var parts = trial.spec().underbody().parts();
    var rail = new BoxContact(parts.getFirst(), new Vector3(0, 0, z), LEVEL);
    assertEquals(expectedMm, rail.separation(BUMP) * 1000, .05);
    var plate = new BoxContact(parts.get(4), new Vector3(0, 0, z), LEVEL);
    assertEquals(
        13.63 - wear / Math.cos(ANGLE), plate.separation(BUMP) * 1000 / Math.cos(ANGLE), .05);
    trial.friction *= .8;
    var reduced =
        new BoxContact(trial.spec().underbody().parts().getFirst(), new Vector3(0, 0, z), LEVEL);
    assertEquals(expectedMm, reduced.separation(BUMP) * 1000, .05);
  }

  @Test
  void longBeamTouchesMidSpanWithAllFourWheelsInTheAir() {
    var trial = new RampRig();
    trial.beam = .04445;
    var origin = new Vector3(0, 0, TOP - trial.beam);
    var rail = new BoxContact(trial.spec().underbody().parts().getFirst(), origin, LEVEL);
    assertEquals(0, rail.separation(BUMP), 1e-9);
    var patch = rail.patch(BUMP);
    assertEquals(4, patch.size());
    for (var p : patch) {
      assertEquals(BUMP.crestLength() / 2, Math.abs(p.point().x()), 1e-7);
      assertEquals(1, p.normal().z(), 1e-9);
      assertTrue((p.faces() & Ramp.CREST) != 0);
    }
    for (var wheel : trial.spec().wheels()) {
      var hub = origin.plus(new Vector3(wheel.x(), wheel.y(), RADIUS));
      assertEquals(.032216, BUMP.wheel(hub, RADIUS).gap(), 1e-5);
    }
  }

  @ParameterizedTest
  @CsvSource({"false,0,-1.73", "true,0,-1.56", "false,4,-5.87"})
  void innerEdgeOfLeadingPlateAtTheCrest(boolean chamfer, double wear, double expectedMm) {
    var trial = new RampRig();
    trial.chamfer = chamfer;
    trial.wear = wear / 1000;
    for (int sign : new int[] {1, -1}) {
      double tilt = Math.asin(.2041 * Math.tan(ANGLE) / AXLE);
      var axes = Axes.of(0, -sign * tilt, 0);
      double z =
          LIP
              + (.56388 - AXLE * Math.cos(tilt)) * Math.tan(ANGLE)
              + (RADIUS - trial.wear) / Math.cos(ANGLE);
      var origin = new Vector3(-sign * .2041, 0, z).minus(axes.up().times(RADIUS));
      for (var wheel : trial.spec().wheels()) {
        var hub = origin.plus(axes.rotate(wheel.x(), wheel.y(), RADIUS));
        assertEquals(0, BUMP.wheel(hub, RADIUS - trial.wear).gap(), 1e-8);
      }
      int caught = 0;
      for (var part : trial.spec().underbody().parts()) {
        var box = new BoxContact(part, origin, axes);
        double gap = box.separation(BUMP);
        if (gap >= 0) continue;
        assertTrue(part.name().startsWith("Side" + sign + ":"));
        var contacts = box.patch(BUMP);
        assertFalse(contacts.isEmpty());
        assertEquals(expectedMm, 1000 * gap / contacts.getFirst().normal().z(), .15);
        caught++;
      }
      assertEquals(2, caught);
    }
  }

  @Test
  void diagonalClearanceUsesClosestPointsNotAxisProjection() {
    var part = new Part("edge", 0, .88, .3, .1, TOP + .04, .02);
    var box = new BoxContact(part, Vector3.ZERO, LEVEL);
    assertEquals(.04, box.separation(BUMP), 1e-9);
    assertEquals(.05, box.clearance(BUMP, box.floorGap()), 1e-9);
  }
}
