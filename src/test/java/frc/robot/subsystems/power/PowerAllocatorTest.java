// 验证优先级与同级分配，以及各负载保底冲突。
// 覆盖预算充足、部分满足和零需求。
package frc.robot.subsystems.power;

import static frc.robot.subsystems.power.PowerAllocator.Priority.*;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.power.PowerAllocator.Request;
import org.junit.jupiter.api.Test;

class PowerAllocatorTest {
  @Test
  void prioritizesThenSplitsProportionallyInCallerOrder() {
    Request[] loads = {
      new Request(LOW, 30, 0),
      new Request(HIGH, 40, 0),
      new Request(ESSENTIAL, 50, 35),
      new Request(HIGH, 20, 0)
    };
    assertArrayEquals(
        new double[] {30, 40, 50, 20}, PowerAllocator.allocate(150, loads).granted(), 1e-9);
    assertArrayEquals(
        new double[] {0, 20, 50, 10}, PowerAllocator.allocate(80, loads).granted(), 1e-9);
  }

  @Test
  void honorsIndividualFloorsWithoutOverspending() {
    Request[] loads = {
      new Request(ESSENTIAL, 80, 10), new Request(ESSENTIAL, 20, 30), new Request(LOW, 20, 0)
    };
    assertArrayEquals(new double[] {30, 20, 0}, PowerAllocator.allocate(50, loads).granted(), 1e-9);
    var shortage = PowerAllocator.allocate(15, loads);
    assertTrue(shortage.shortfall());
    assertArrayEquals(new double[] {5, 10, 0}, shortage.granted(), 1e-9);
  }

  @Test
  void emptyAndIdleRequestsStayNeutral() {
    assertEquals(0, PowerAllocator.allocate(0).granted().length);
    var result =
        PowerAllocator.allocate(0, new Request(ESSENTIAL, 0, 35), new Request(NORMAL, 1, 0));
    assertEquals(1, result.scale(0, 0));
    assertEquals(0, result.scale(1, 1));
  }
}
