// 独立消费示例，比较两台车斜着滑过两种宽度的门。
// 没有机器人主类、设备或底盘控制器，关闭地面摩擦以单独检查几何。
package example;

import java.util.List;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.MujocoWorld.Velocity;
import org.frcsim.swerve.BrushTire;
import org.frcsim.swerve.ChassisSpec;
import org.frcsim.swerve.ChassisSpec.Part;
import org.frcsim.swerve.ChassisSpec.Steering;
import org.frcsim.swerve.ChassisSpec.Underbody;
import org.frcsim.swerve.ChassisSpec.Wheel;
import org.frcsim.swerve.ChassisSpec.WheelDynamics;

public final class Passage {
  public static void main(String[] args) {
    for (double width : new double[] {.90, .82}) {
      for (double opening : new double[] {1.1, 1.0}) {
        boolean contact = touches(width, opening);
        System.out.printf("width=%.2f m opening=%.2f m contact=%b%n", width, opening, contact);

        if (contact != (width == .90 && opening == 1.0)) {
          throw new AssertionError("通道净空不符");
        }
      }
    }
  }

  static boolean touches(double width, double opening) {
    try (var arena = new MujocoWorld(.001)) {
      for (int side : new int[] {-1, 1}) {
        arena.box("side" + side, new Pose(2, side * (opening + 1) / 2, 0), .5, 1);
      }

      var wheels =
          List.of(new Wheel(.3, .3), new Wheel(.3, -.3), new Wheel(-.3, .3), new Wheel(-.3, -.3));
      var vehicle =
          new ChassisSpec(
              50,
              10,
              new Part("Bumper", 0, 0, .9, width, .1265, .127),
              .4,
              Underbody.estimate(.2, .05, 10, .9, width, .2, List.of()),
              new WheelDynamics(.05, .0025, 0, new BrushTire(8000, 6000, .01, 0), 0),
              new Steering(.01, 0),
              wheels);
      var car =
          arena.car("demo", vehicle, new Pose(0, 0, Math.toRadians(10)), new Velocity(2, 0, 0));

      while (arena.time() < 2) {
        if (!arena.step().isEmpty()) {
          return true;
        }
      }

      if (car.state().pose().x() < 3.9) {
        throw new AssertionError("未穿过通道");
      }

      return false;
    }
  }
}
