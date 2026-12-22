// 验证仿真用的硬限位：位置限制在行程内，顶在限位上还朝限位方向运动时速度为 0。
// 行程限制只作用于独立模型，不改写设备电流或控制器状态。
package org.frcsim.physics;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class HardStopSimTest {
  private final HardStopSim limit = new HardStopSim(-1.0, 2.0);

  @Test
  void clampKeepsPositionInsideTravel() {
    assertEquals(-1.0, limit.clamp(-3.0));
    assertEquals(2.0, limit.clamp(5.0));
    assertEquals(0.25, limit.clamp(0.25));
  }

  @Test
  void pushingIntoAStopStopsVelocity() {
    assertEquals(0.0, limit.stopAtLimit(-1.0, -0.5));
    assertEquals(0.0, limit.stopAtLimit(2.0, 0.5));
  }

  @Test
  void movingAwayOrInsideKeepsVelocity() {
    // 离开限位方向运动。
    assertEquals(0.4, limit.stopAtLimit(-1.0, 0.4));
    assertEquals(-0.4, limit.stopAtLimit(2.0, -0.4));
    // 在行程内运动。
    assertEquals(0.6, limit.stopAtLimit(0.5, 0.6));
  }
}
