// 2024 Crescendo 场地，按蓝方坐标放置Stage 支脚、Speaker 和两端斜墙。
// 只保留保险杠高度的固定轮廓，PASSAGE 为通道测试的起点。
package crescendo;

import static org.wpilib.math.util.Units.inchesToMeters;

import layout.ArenaLayout;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public final class Crescendo {
  public static final String PASSAGE = "4.3,4.1055,0";

  private Crescendo() {}

  public static void build(ArenaLayout layout, double length, double width) {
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
}
