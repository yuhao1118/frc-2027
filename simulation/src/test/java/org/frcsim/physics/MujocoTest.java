// 使用真实的无窗口动态库检查固定步推进和异常回收。
// 反复独立创建模型，验证不共享时间，关闭后不再进入 JNI。
package org.frcsim.physics;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

class MujocoTest {
  @Test
  void nativeLifecycle() {
    assertEquals("3.11.0", Mujoco.version());
    String xml =
        "<mujoco><option timestep='0.001'/><worldbody><geom type='plane' size='0 0 1'/></worldbody></mujoco>";
    for (int n = 0; n < 100; n++) {
      var world = new Mujoco(xml);
      try (world) {
        for (int step = 1; step <= 10; step++) assertEquals(step * .001, world.step(), 1e-12);
      }
      world.close();
      assertThrows(IllegalStateException.class, world::step);
    }
    assertThrows(IllegalStateException.class, () -> new Mujoco("<bad"));
    assertThrows(
        IllegalStateException.class,
        () -> new Mujoco("<mujoco><worldbody><body><freejoint/></body></worldbody></mujoco>"));
  }
}
