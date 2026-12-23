// 练习场的尺寸、标线、软桩与硬障碍，坐标原点在蓝方左下角。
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

  public static final Bounds CONE_ZONE = new Bounds(.25, 3, 7.75, 7);
  public static final Bounds STRAIGHT = new Bounds(.25, .10, 16.25, 1.90);
  public static final double CONE_RADIUS = .12;
  public static final List<Point> CONES =
      List.of(new Point(2, 5), new Point(4, 5), new Point(6, 5));

  public static void build(ArenaLayout layout, boolean blocked, boolean blockLane) {
    layout.perimeter();
    var island = Obstacles.ISLAND;
    layout.box("Island", island.west(), island.south(), island.east(), island.north());
    for (var post : Obstacles.POSTS) layout.disk(post.name(), post.x(), post.y(), post.radius());
    if (blocked) layout.box("Block", 3.15, 1.1, 3.3, 2.9);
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
    for (var area : List.of(Obstacles.PARK, CONE_ZONE, STRAIGHT))
      layout.mark(area.west(), area.south(), area.east(), area.north());
    layout.markLine(Obstacles.START_X, 3, 5);
    if (blockLane) layout.box("Block", 5, .25, 5.15, 1.75);
    for (var cone : CONES) layout.markCircle(cone.x(), cone.y(), CONE_RADIUS);
    for (var spot : PracticeStart.values())
      layout.markCircle(spot.start().x(), spot.start().y(), .10);
  }
}
