// 往年场地仅取保险杠高度的固定轮廓，统一在蓝方坐标系布场。
// 图纸标英寸，坐标、近似和暂不模拟的部件见同一任务的场地复核表。
package frc.robot.sim;

import static org.wpilib.math.util.Units.inchesToMeters;

import frc.robot.field.Season;
import frc.robot.sim.WorldOptions.Exercise;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

final class SeasonGeometry {
  private SeasonGeometry() {}

  static String start(Season season, Exercise exercise) {
    if (exercise == Exercise.PASSAGE)
      return switch (season) {
        case CRESCENDO -> "4.3,4.1055,0";
        case REEFSCAPE -> "6.7,2.5,0";
        case REBUILT -> "3.1,0.64,0";
      };
    if (exercise == Exercise.FIELD) return "2," + (season.layout().width / 2) + ",0";
    return "2,2,0";
  }

  static void build(ArenaLayout layout, String world, double length, double width) {
    layout.perimeter();
    switch (world) {
      case "2024" -> crescendo(layout, length, width);
      case "2025" -> reefscape(layout, length, width);
      case "2026" -> rebuilt(layout, length, width);
      default -> throw new IllegalArgumentException("未知历史场地 " + world);
    }
  }

  private static void crescendo(ArenaLayout layout, double length, double width) {
    double cut = inchesToMeters(76.1);
    double height = cut * Math.tan(Math.PI / 6);
    double middle = width / 2;
    double radius = inchesToMeters(85.90 + 12 * (Math.cos(Math.PI / 6) + .5)) / Math.sqrt(3);
    double center = inchesToMeters((209.48 + 182.73 * 2) / 3);
    // 左右两侧仅镜像 X。Stage 的三个角分别留出穿越空间。
    for (int side : new int[] {1, -1}) {
      String id = "Blue";
      double wall = 0;
      if (side < 0) {
        wall = length;
        id = "Red";
      }
      layout.corner(id + "Source", wall, 0, side * cut, height);
      double y = inchesToMeters(218.42);
      double front = wall + side * inchesToMeters(36.125);
      double near = inchesToMeters(77.96 / 2);
      double far = inchesToMeters(41.0 / 2);
      layout.polygon(
          id + "Speaker",
          new Translation2d(wall, y - near),
          new Translation2d(front, y - far),
          new Translation2d(front, y + far),
          new Translation2d(wall, y + near));
      for (int i = 0; i < 3; i++) {
        double angle = i * 2 * Math.PI / 3;
        double x = wall + side * (center - radius * Math.cos(angle));
        double legY = middle + radius * Math.sin(angle);
        var pose = new Pose2d(x, legY, new Rotation2d(-side * angle));
        layout.square(id + "Stage" + i, pose, inchesToMeters(12));
      }
    }
  }

  private static void reefscape(ArenaLayout layout, double length, double width) {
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

  private static void rebuilt(ArenaLayout layout, double length, double width) {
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
