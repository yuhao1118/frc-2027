// 使用真实的无窗口动态库检查固定步推进和异常回收。
// 反复独立创建模型，验证不共享时间，关闭后不再进入 JNI。
package org.frcsim.physics;

import static org.junit.jupiter.api.Assertions.*;

import java.util.Collections;
import org.frcsim.physics.SwerveChassis.Input;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class MujocoTest {
  @Tag("world")
  @Test
  void nativeLifecycle() {
    assertEquals("3.11.0", Mujoco.version());

    String xml =
        "<mujoco><option timestep='0.001'/><worldbody><geom type='plane' size='0 0 1'/></worldbody></mujoco>";

    for (int n = 0; n < 100; n++) {
      var world = new Mujoco(xml);

      try (world) {
        for (int step = 1; step <= 10; step++) {
          assertEquals(step * .001, world.step(), 1e-12);
        }
      }

      world.close();
      assertThrows(IllegalStateException.class, world::step);
    }

    assertThrows(IllegalStateException.class, () -> new Mujoco("<bad"));
    assertThrows(
        IllegalStateException.class,
        () -> new Mujoco("<mujoco><worldbody><body><freejoint/></body></worldbody></mujoco>"));
  }

  private static String model(double dt) {
    var model = new Mjcf();
    model.car(0, new RampRig().spec(), RampRig.ORIGIN, 0, 0, 0);
    return model.xml(dt);
  }

  @Test
  void rejectsMismatchedDevicesAndAdditionalContactFriction() {
    var xml = model(.001);

    try (var world = new Mujoco(xml)) {
      assertThrows(IllegalStateException.class, () -> world.bind(new double[6]));
    }

    try (var world = new Mujoco(xml.replace("v0_s2", "unwired"))) {
      assertThrows(IllegalStateException.class, () -> world.bind(new double[3]));
    }

    try (var world = new Mujoco(xml.replace("condim='1'", "condim='3'"))) {
      world.bind(new double[3]);
      assertThrows(
          IllegalStateException.class,
          () -> {
            for (int i = 0; i < 5; i++) {
              world.prepare();
              world.step();
            }
          });
    }
  }

  @Tag("advisory")
  @ParameterizedTest
  @ValueSource(doubles = {.001, .0005})
  void compareNativeOnlyOnSeparateTestBench(double dt) {
    // 只在这一副台架用普通三维接触。地毯不再标成刷毛支撑面，手动按相同扭矩驱动。
    String xml =
        model(dt)
            .replace("group='1'", "group='0'")
            .replace("condim='1'", "condim='3' friction='1.2 1.2 .005 .0001 .0001'");

    try (var world = new Mujoco(xml);
        var arena = new MujocoWorld(dt)) {
      var car = arena.car("comparison", new RampRig().spec(), RampRig.ORIGIN);
      car.drive(Collections.nCopies(4, new Input(1.35, 0)));
      world.bind(new double[3]);

      for (int i = 0; i < 4; i++) {
        world.torque(i, 1.35, 0);
      }

      for (int j = 0; j < Math.round(1 / dt); j++) {
        int contacts = world.prepare();

        for (int i = 0; i < contacts; i++) {
          assertEquals(-1, world.tires.get(i * Mujoco.TIRE));
        }

        world.step();
        world.sample();
        arena.step();
      }

      double nativeSpeed = world.car(0).get(16);
      System.out.printf(
          "dt %.4f native %.5f brush %.5f%n",
          dt, nativeSpeed, car.state().spatial().centerVelocity().x());

      assertTrue(nativeSpeed > 1);
      assertTrue(car.state().fieldVelocity().vx() > 1);
    }
  }
}
