// 独立消费示例，比较两台车斜着滑过两种宽度的门。
// 没有机器人主类、设备或底盘控制器，关闭地面摩擦以单独检查几何。
package example;

import java.util.List;
import org.frcsim.Arena;
import org.frcsim.Arena.Pose;
import org.frcsim.Arena.Velocity;
import org.frcsim.ChassisSpec;
import org.frcsim.ChassisSpec.Wheel;

public final class Passage {
  public static void main(String[] args) {
    for (double width : new double[] {.90, .82}) {
      for (double opening : new double[] {1.1, 1.0}) {
        boolean contact = touches(width, opening);
        System.out.printf("width=%.2f m opening=%.2f m contact=%b%n", width, opening, contact);
        if (contact != (width == .90 && opening == 1.0)) throw new AssertionError("通道净空不符");
      }
    }
  }

  static boolean touches(double width, double opening) {
    var arena = new Arena(.0025);
    for (int side : new int[] {-1, 1}) {
      arena.box("side" + side, new Pose(2, side * (opening + 1) / 2, 0), .5, 1);
    }
    var wheels =
        List.of(
            new Wheel(.3, .3, .25),
            new Wheel(.3, -.3, .25),
            new Wheel(-.3, .3, .25),
            new Wheel(-.3, -.3, .25));
    var vehicle = new ChassisSpec(50, 10, .9, width, .05, .0025, 0, 0, .4, 0, wheels);
    var car = arena.car("demo", vehicle, new Pose(0, 0, Math.toRadians(10)), new Velocity(2, 0, 0));
    while (arena.time() < 2) {
      if (!arena.step().isEmpty()) return true;
    }
    if (car.state().pose().x() < 3.9) throw new AssertionError("未穿过通道");
    return false;
  }
}
