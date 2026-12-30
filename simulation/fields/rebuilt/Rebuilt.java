// 2026 Rebuilt 场地，按场地中心坐标放置 Hub、通道和 Tower 支脚。
// 只保留保险杠高度的固定轮廓，PASSAGE 为通道测试的起点。
package rebuilt;

import static org.wpilib.math.util.UnitConversions.inchesToMeters;

import layout.ArenaLayout;

public final class Rebuilt {
  public static final String PASSAGE = "5.1705,3.3945,180";

  private Rebuilt() {}

  public static void build(ArenaLayout layout, double length, double width) {
    double center = length / 2 - inchesToMeters(182.11);
    double half = inchesToMeters(23.5);
    double low = inchesToMeters(50.35);
    double high = inchesToMeters(50.67);
    double depth = inchesToMeters(12);

    for (int side : new int[] {1, -1}) {
      String id = "Blue";
      double top = width / 2 - low;
      double bottom = -width / 2 + high;
      if (side < 0) {
        id = "Red";
        top = width / 2 - high;
        bottom = -width / 2 + low;
      }
      double x = side * center;
      layout.box(id + "Hub", x - half, -half, x + half, half);
      layout.box(id + "South", x - depth / 2, top - depth, x + depth / 2, top);
      layout.box(id + "North", x - depth / 2, bottom, x + depth / 2, bottom + depth);
      layout.mark(x - half, bottom + depth, x + half, -half);
      layout.mark(x - half, half, x + half, top - depth);

      // 地面薄板可通过。只有两根立柱会阻挡保险杠，低横杆以上不判接触。
      double tower = side * inchesToMeters(11.38);
      double postX = side * (length / 2 - inchesToMeters(41.75));
      double halfDepth = inchesToMeters(1.75);
      double halfWidth = inchesToMeters(.75);

      for (int sign : new int[] {1, -1}) {
        double y = tower - sign * inchesToMeters(16.875);
        layout.box(
            id + "Tower" + sign,
            postX - halfDepth,
            y - halfWidth,
            postX + halfDepth,
            y + halfWidth);
      }
    }
  }
}
