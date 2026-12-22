// 综合场的刚性障碍与地面标记，使用 Course 相同的蓝方坐标。
// 圆柱中心、半径和边线供碰撞、摆位及练习计时共用。
package org.frcsim.course;

import java.util.List;
import org.frcsim.course.Course.Bounds;

public final class Obstacles {
  private Obstacles() {}

  public record Post(String name, double x, double y, double radius) {}

  /** 纵向直坡沿场地 X 轴，坡口和顶高均从地毯量起。 */
  public record Bump(
      double x, double y, double length, double width, double lip, double height, double angle) {}

  public static final Bump BUMP =
      new Bump(12, 7.15, 1.12776, 1.60, .015494, .1654302, Math.toRadians(15));
  public static final Bounds ISLAND = new Bounds(7.9, 3, 8.6, 5);
  public static final Bounds PARK = new Bounds(14.5, 3.3, 15.9, 4.7);
  public static final double START_X = 5.5;
  public static final Post SOUTH = new Post("SouthPost", 11.5, 3.08, .32);
  public static final Post NORTH = new Post("NorthPost", 11.5, 4.92, .32);
  public static final Post LAST = new Post("MiddlePost", 13.5, 4, .32);
  public static final List<Post> POSTS = List.of(SOUTH, NORTH, LAST);
}
