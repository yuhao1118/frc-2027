// 2025 Reefscape 场地，按场地中心坐标放置 Reef、Barge 和四角斜墙。
// 只保留保险杠高度的固定轮廓，PASSAGE 为通道测试的起点。
package reefscape;

import static org.wpilib.math.util.UnitConversions.inchesToMeters;

import layout.ArenaLayout;
import org.wpilib.math.geometry.Translation2d;

public final class Reefscape {
  public static final String PASSAGE = "2.074,1.526,180";

  private Reefscape() {}

  public static void build(ArenaLayout layout, double length, double width) {
    double cut = inchesToMeters(48 + 249.49 - 231.66);
    double height = (width - inchesToMeters(217.25)) / 2;

    double halfLength = length / 2;
    double halfWidth = width / 2;
    layout.corner("SourceSW", halfLength, halfWidth, -cut, -height);
    layout.corner("SourceNW", halfLength, -halfWidth, -cut, height);
    layout.corner("SourceSE", -halfLength, halfWidth, cut, -height);
    layout.corner("SourceNE", -halfLength, -halfWidth, cut, height);
    double center = halfLength - inchesToMeters(144 + 65.49 / 2);
    reef(layout, "BlueReef", center);
    reef(layout, "RedReef", -center);

    // 两端支脚在护栏外，场内仅保留中心桁架与斜撑近地部分的包络。
    double bargeX = inchesToMeters(30);
    double bargeY = inchesToMeters(6);
    layout.box("Barge", -bargeX, -bargeY, bargeX, bargeY);
  }

  private static void reef(ArenaLayout layout, String id, double x) {
    var vertices = new Translation2d[6];
    double radius = inchesToMeters(65.49) / Math.sqrt(3);

    for (int i = 0; i < 6; i++) {
      double a = Math.PI / 6 + i * Math.PI / 3;
      vertices[i] = new Translation2d(x + radius * Math.cos(a), radius * Math.sin(a));
    }

    layout.polygon(id, vertices);
  }
}
