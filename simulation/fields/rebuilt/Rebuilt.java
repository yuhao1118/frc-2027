// 2026 Rebuilt 场地，按蓝方坐标放置Hub、通道和 Tower 支脚。
// 只保留保险杠高度的固定轮廓，PASSAGE 为通道测试的起点。
package rebuilt;

import static org.wpilib.math.util.Units.inchesToMeters;

import layout.ArenaLayout;

public final class Rebuilt {
  public static final String PASSAGE = "3.1,0.64,0";

  private Rebuilt() {}

  public static void build(ArenaLayout layout, double length, double width) {
    double center = inchesToMeters(182.11);
    double middle = width / 2;
    double half = inchesToMeters(23.5);
    double low = inchesToMeters(50.35);
    double high = inchesToMeters(50.67);
    double depth = inchesToMeters(12);

    for (double x : new double[] {center, length - center}) {
      String id = "Blue";
      double wall = 0;
      int side = 1;

      if (x > length / 2) {
        id = "Red";
        wall = length;
        side = -1;
      }

      layout.box(id + "Hub", x - half, middle - half, x + half, middle + half);
      double start = low, end = width - high;

      if (side < 0) {
        start = high;
        end = width - low;
      }

      layout.box(id + "South", x - depth / 2, start, x + depth / 2, start + depth);
      layout.box(id + "North", x - depth / 2, end - depth, x + depth / 2, end);
      layout.mark(x - half, start + depth, x + half, middle - half);
      layout.mark(x - half, middle + half, x + half, end - depth);

      // 地面薄板可通过。只有两根立柱会阻挡保险杠，低横杆以上不判接触。
      double tower = middle - side * inchesToMeters(11.38);
      double postX = wall + side * inchesToMeters(41.75);
      double halfDepth = inchesToMeters(1.75);
      double halfWidth = inchesToMeters(.75);

      for (int sign : new int[] {1, -1}) {
        double y = tower + sign * inchesToMeters(16.875);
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
