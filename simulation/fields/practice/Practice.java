// 练习场的尺寸、标线、软桩与硬障碍，场地中心为原点，+X 指向蓝墙。
// 封路只用于指定试验，桩筒和摆车标记不产生碰撞。
package practice;

import java.util.List;
import layout.ArenaLayout;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.Ramp;

public final class Practice {
  private Practice() {}

  public static final String VERSION = "practice-v3";
  public static final double LENGTH = 16.518;
  public static final double WIDTH = 8.043;

  public record Bounds(double west, double south, double east, double north) {}

  public record Point(double x, double y) {}

  public static final Bounds CONE_ZONE = new Bounds(.509, -2.9785, 8.009, 1.0215);
  public static final Bounds STRAIGHT = new Bounds(-7.991, 2.1215, 8.009, 3.9215);
  public static final double CONE_RADIUS = .12;
  public static final List<Point> CONES =
      List.of(new Point(6.259, -.9785), new Point(4.259, -.9785), new Point(2.259, -.9785));

  public static void build(ArenaLayout layout, boolean blockLane) {
    layout.perimeter();
    var island = Obstacles.ISLAND;
    layout.box("Island", island.west(), island.south(), island.east(), island.north());

    for (var post : Obstacles.POSTS) {
      layout.disk(post.name(), post.x(), post.y(), post.radius());
    }

    var bump = Obstacles.BUMP;
    var ramp =
        new Ramp(
            new Pose(bump.x(), bump.y(), 0),
            bump.length(),
            bump.width(),
            bump.lip(),
            bump.height(),
            bump.angle());

    layout.ramp("Bump", ramp);

    for (var area : List.of(Obstacles.PARK, CONE_ZONE, STRAIGHT)) {
      layout.mark(area.west(), area.south(), area.east(), area.north());
    }

    layout.markLine(Obstacles.START_X, -.9785, 1.0215);

    if (blockLane) {
      layout.box("Block", 3.109, 2.2715, 3.259, 3.7715);
    }

    for (var cone : CONES) {
      layout.markCircle(cone.x(), cone.y(), CONE_RADIUS);
    }

    // 双八字、冲刺和蛇形练习的摆车标记。
    layout.markCircle(4.259, .0215, .10);
    layout.markCircle(6.259, 3.0215, .10);
    layout.markCircle(7.259, -.9785, .10);
  }
}
