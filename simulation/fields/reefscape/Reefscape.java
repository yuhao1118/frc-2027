// 2025 Reefscape 场地，按蓝方坐标放置Reef、Barge 和四角斜墙。
// 只保留保险杠高度的固定轮廓，PASSAGE 为通道测试的起点。
package reefscape;

import static org.wpilib.math.util.Units.inchesToMeters;

import layout.ArenaLayout;
import org.wpilib.math.geometry.Translation2d;

public final class Reefscape {
  public static final String PASSAGE = "6.7,2.5,0";

  private Reefscape() {}

  public static void build(ArenaLayout layout, double length, double width) {
    double cut = inchesToMeters(48 + 249.49 - 231.66);
    double height = (width - inchesToMeters(217.25)) / 2;

    layout.corner("SourceSW", 0, 0, cut, height);
    layout.corner("SourceNW", 0, width, cut, -height);
    layout.corner("SourceSE", length, 0, -cut, height);
    layout.corner("SourceNE", length, width, -cut, -height);
    double center = inchesToMeters(144 + 65.49 / 2);
    reef(layout, "BlueReef", center, width / 2);
    reef(layout, "RedReef", length - center, width / 2);

    // 两端支脚在护栏外，场内仅保留中心桁架与斜撑近地部分的包络。
    double halfLength = inchesToMeters(30);
    double halfWidth = inchesToMeters(6);

    layout.box(
        "Barge",
        length / 2 - halfLength,
        width / 2 - halfWidth,
        length / 2 + halfLength,
        width / 2 + halfWidth);
  }

  private static void reef(ArenaLayout layout, String id, double x, double y) {
    var vertices = new Translation2d[6];
    double radius = inchesToMeters(65.49) / Math.sqrt(3);

    for (int i = 0; i < 6; i++) {
      double a = Math.PI / 6 + i * Math.PI / 3;
      vertices[i] = new Translation2d(x + radius * Math.cos(a), y + radius * Math.sin(a));
    }

    layout.polygon(id, vertices);
  }
}
