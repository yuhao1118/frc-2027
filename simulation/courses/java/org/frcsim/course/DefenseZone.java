// 历史场地只守中场空地。训练场把窄门和末柱之间的安全中心线接到北侧绕行线。
// 场地坐标单位为米。区域用来约束对手选点，不是拦截车体的隐形墙。
package org.frcsim.course;

import org.frcsim.defense.Defender.Zone;
import org.frcsim.physics.MujocoWorld.Point;

public record DefenseZone(
    Point home, double west, double east, double south, double north, boolean practice)
    implements Zone {
  public static DefenseZone forWorld(String world) {
    return switch (world) {
      case "practice" -> new DefenseZone(new Point(10, 4), 9.4, 15, 2.6, 7.2, true);
      case "2024" -> new DefenseZone(new Point(8.27, 4.1), 6.75, 9.8, 1, 7.2, false);
      case "2025" -> new DefenseZone(new Point(8.77, 2.05), 6.35, 11.2, 1, 3.1, false);
      case "2026" -> new DefenseZone(new Point(8.26, 4.02), 6, 10.5, .9, 7.1, false);
      default -> throw new IllegalArgumentException("该场地没有防区 " + world);
    };
  }

  @Override
  public Point guard(Point forecast) {
    if (!near(forecast.x())) return home;
    double low = Math.max(south, home.y() - 1.5);
    double high = Math.min(north, home.y() + 1.5);
    if (practice) low = 2.5;
    return new Point(home.x(), Math.clamp(forecast.y(), low, high));
  }

  @Override
  public boolean near(double x) {
    return x >= west - 3.5 && x <= east + 2;
  }

  @Override
  public Point steer(Point self, Point goal) {
    double x = Math.clamp(goal.x(), west, east);
    double y = Math.clamp(goal.y(), south, north);
    if (!practice) return new Point(x, y);
    // 被顶入两柱之间时先顺门轴进退，不向侧面转到柱上。
    if (Math.abs(self.x() - 11.5) < 1.04 && Math.abs(self.y() - 4) < .37) {
      if (x >= 11.5) return new Point(12.5, 4);
      return new Point(10, 4);
    }
    // 窄门间隙不足以保证打横通过。跨柱时先绕北边，同一侧可以直接接近。
    int lane = lane(self.x());
    int target = lane(x);
    // 北柱外缘 y=5.24，直坡南沿 y=6.35。走中间的 5.80，离目标 2 cm 再横穿，给转向惯性留量。
    if (lane != target && self.y() < 5.78) return new Point(mid(lane), 5.80);
    if (y < 5.78) {
      if (target == 0) x = Math.min(x, 10.46);
      if (target == 1) x = mid(target);
      if (target == 2) x = Math.max(x, 14.54);
      if (lane != target || self.y() >= 5.78 && Math.abs(self.x() - x) > .24)
        return new Point(x, 5.80);
    }
    return new Point(x, y);
  }

  private static int lane(double x) {
    if (x < 11.5) return 0;
    if (x < 13.5) return 1;
    return 2;
  }

  private static double mid(int lane) {
    return switch (lane) {
      case 0 -> 10;
      case 1 -> 12.5;
      default -> 14.65;
    };
  }
}
