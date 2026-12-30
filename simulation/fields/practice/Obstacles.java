// 综合场的刚性障碍与地面标记，采用场地中心坐标。
// 圆柱中心、半径和边线供碰撞、摆位及场地显示共用。
package practice;

import java.util.List;
import practice.Practice.Bounds;

public final class Obstacles {
  private Obstacles() {}

  public record Post(String name, double x, double y, double radius) {}

  /** 纵向直坡沿场地 X 轴，坡口和顶高均从地毯量起。 */
  public record Bump(
      double x, double y, double length, double width, double lip, double height, double angle) {}

  public static final Bump BUMP =
      new Bump(-3.741, -3.1285, 1.12776, 1.60, .015494, .1654302, Math.toRadians(15));
  public static final Bounds ISLAND = new Bounds(-.341, -.9785, .359, 1.0215);
  public static final Bounds PARK = new Bounds(-7.641, -.6785, -6.241, .7215);
  public static final double START_X = 2.759;
  public static final Post SOUTH = new Post("SouthPost", -3.241, .9415, .32);
  public static final Post NORTH = new Post("NorthPost", -3.241, -.8985, .32);
  public static final Post LAST = new Post("MiddlePost", -5.241, .0215, .32);
  public static final List<Post> POSTS =
      List.of(
          SOUTH,
          NORTH,
          LAST,
          new Post("PostA", 6.259, -.9785, .12),
          new Post("PostB", 4.259, -.9785, .12),
          new Post("PostC", 2.259, -.9785, .12));
}
