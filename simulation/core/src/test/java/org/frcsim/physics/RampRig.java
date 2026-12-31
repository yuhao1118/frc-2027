// 用独立尺寸搭出一辆四轮试验车和直坡，坐标原点在坡脊投影上。
// 可以只换梁、板、重心或轮胎，物理库不读取机器人工程或赛季资产。
package org.frcsim.physics;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.List;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.SwerveChassis.Input;
import org.frcsim.physics.SwerveChassis.State;
import org.frcsim.swerve.BrushTire;
import org.frcsim.swerve.ChassisSpec;
import org.frcsim.swerve.ChassisSpec.Part;
import org.frcsim.swerve.ChassisSpec.Steering;
import org.frcsim.swerve.ChassisSpec.Underbody;
import org.frcsim.swerve.ChassisSpec.Wheel;
import org.frcsim.swerve.ChassisSpec.WheelDynamics;

final class RampRig {
  static final double STEP = .001;
  static final double AXLE = .301361;
  static final double RADIUS = .0508;
  static final double ANGLE = Math.toRadians(15);
  static final double TOP = .1654302;
  static final double LIP = .015494;
  static final Pose ORIGIN = new Pose(0, 0, 0);
  static final Ramp BUMP = ramp(ORIGIN);

  double beam = .100;
  double wear;
  double friction = 1.2;
  double skid = .2;
  double height = .20;
  boolean chamfer;
  final List<Part> extras = new ArrayList<>();

  static Ramp ramp(Pose center) {
    return new Ramp(center, 1.12776, 1.60, LIP, TOP, ANGLE);
  }

  static MujocoWorld arena(double step) {
    var arena = new MujocoWorld(step);
    arena.ramp("ridge", BUMP);
    return arena;
  }

  // 试验用的线性转矩转速特性。自由轮缘速度由小题给出，轮端峰值 7 N·m。
  static void drive(SwerveChassis car, double freeSpeed) {
    car.drive(
        car.state().wheels().stream()
            .map(
                w ->
                    new Input(
                        Math.clamp((freeSpeed - RADIUS * w.radiansPerSecond()) * 8, -7., 7.), 0))
            .toList());
  }

  static State run(MujocoWorld arena, SwerveChassis car, double freeSpeed) {
    drive(car, freeSpeed);
    assertTrue(arena.step().isEmpty());

    var state = car.state();
    assertLoads(state);

    return state;
  }

  static void assertLoads(State state) {
    var m = state.spatial();
    assertEquals("", m.firstFault());

    for (var w : state.wheels()) {
      assertTrue(w.gap() >= -.003 && w.normalImpulse() >= 0);
      assertTrue(w.tractionImpulse() <= w.gripLimit() + 1e-6);
      assertEquals(1.2 * w.normalImpulse(), w.gripLimit(), 1e-6);

      if (w.normalImpulse() == 0) {
        assertEquals(0, w.longitudinalSlip());
        assertEquals(0, w.tractionImpulse());
      }
    }

    for (var part : m.parts()) {
      assertTrue(part.gap() >= -.003 && part.normalImpulse() >= 0);
    }
  }

  static boolean airborne(State state) {
    for (var wheel : state.wheels()) {
      if (wheel.gap() <= .001 || wheel.normalImpulse() > 1e-6 || wheel.tractionImpulse() > 1e-6) {
        return false;
      }
    }

    for (var part : state.spatial().parts()) {
      if (part.gap() <= .001 || part.normalImpulse() > 1e-6) {
        return false;
      }
    }

    return true;
  }

  ChassisSpec spec() {
    var parts = new ArrayList<Part>();

    for (int sign : new int[] {1, -1}) {
      parts.add(new Part("Rail" + sign, 0, sign * .355336, .736072, .0254, beam, .0508));
      parts.add(new Part("Cross" + sign, sign * .355336, 0, .0254, .685272, beam, .0508));
    }

    double outer = .368036;
    double inner = .209286;
    double shortEdge = .342636;

    if (chamfer) {
      outer -= .00396875;
      inner += .000381;
      shortEdge += .000381;
    }

    for (int x : new int[] {1, -1}) {
      for (int y : new int[] {1, -1}) {
        parts.add(
            new Part(
                "Side" + x + ":" + y,
                x * (outer + inner) / 2,
                y * (outer + shortEdge) / 2,
                outer - inner,
                outer - shortEdge,
                .0365125,
                .00794));
        parts.add(
            new Part(
                "End" + x + ":" + y,
                x * (outer + shortEdge) / 2,
                y * (shortEdge + inner) / 2,
                outer - shortEdge,
                shortEdge - inner,
                .0365125,
                .00794));
      }
    }

    parts.addAll(extras);
    return new ChassisSpec(
        46.2,
        10.11099365,
        new Part("Bumper", 0, 0, .9, .9, .1265, .127),
        .4,
        Underbody.estimate(height, RADIUS, 10.11099365, .9, .9, skid, parts),
        new WheelDynamics(RADIUS - wear, .006, .12, new BrushTire(8000, 6000, .01, .012), friction),
        new Steering(.01, 2.5),
        List.of(
            new Wheel(AXLE, AXLE),
            new Wheel(AXLE, -AXLE),
            new Wheel(-AXLE, AXLE),
            new Wheel(-AXLE, -AXLE)));
  }
}
