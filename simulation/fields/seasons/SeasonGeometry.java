// 按启动年份选择历史场地及通道测试起点。
// 统一添加外围护栏，场内几何由各赛季定义。
package seasons;

import crescendo.Crescendo;
import layout.ArenaLayout;
import rebuilt.Rebuilt;
import reefscape.Reefscape;

public final class SeasonGeometry {
  private SeasonGeometry() {}

  public static String passage(String year) {
    return switch (year) {
      case "2024" -> Crescendo.PASSAGE;
      case "2025" -> Reefscape.PASSAGE;
      case "2026" -> Rebuilt.PASSAGE;
      default -> throw new IllegalArgumentException("未知历史场地 " + year);
    };
  }

  public static void build(ArenaLayout layout, String world, double length, double width) {
    layout.perimeter();

    switch (world) {
      case "2024" -> Crescendo.build(layout, length, width);
      case "2025" -> Reefscape.build(layout, length, width);
      case "2026" -> Rebuilt.build(layout, length, width);
      default -> throw new IllegalArgumentException("未知历史场地 " + world);
    }
  }
}
