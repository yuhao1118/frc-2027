// 依据蓝方坐标在同一处定义碰撞实体和 AdvantageScope 轮廓。
// 标线和地面区域只绘制，不产生碰撞。所有摆位按旋转后的完整保险杠检查。
package frc.robot.sim;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.frcsim.Arena;
import org.frcsim.Arena.Point;
import org.frcsim.Arena.Pose;
import org.frcsim.course.Course;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation2d;

final class ArenaLayout {
  private final Arena arena;
  private final double length;
  private final double width;
  private final List<Translation2d[]> solids = new ArrayList<>();
  private final List<Translation2d[]> markings = new ArrayList<>();

  ArenaLayout(double length, double width, Arena arena) {
    this.arena = arena;
    this.length = length;
    this.width = width;
  }

  void perimeter() {
    arena.box("West", new Pose(-.1, width / 2, 0), .2, width + .4);
    arena.box("East", new Pose(length + .1, width / 2, 0), .2, width + .4);
    arena.box("South", new Pose(length / 2, -.1, 0), length, .2);
    arena.box("North", new Pose(length / 2, width + .1, 0), length, .2);
  }

  static boolean slick(double x, double y) {
    return x >= 4.8 && x <= 6.5 && y >= .2 && y <= 1.8;
  }

  static double surface(double x, double y) {
    if (slick(x, y)) return .6;
    return 1;
  }

  void practice(boolean blocked) {
    perimeter();
    box("SouthGate", 7.1, 1.7, 8.9, 3.4);
    box("NorthGate", 7.1, 4.6, 8.9, 6.3);
    disk("SouthPost", 11, 2.1, .32);
    disk("MiddlePost", 12.4, 4, .32);
    disk("NorthPost", 11, 5.9, .32);
    if (blocked) box("Block", 3.15, 1.1, 3.3, 2.9);
    markings.add(rect(4.8, .2, 6.5, 1.8));
    markings.add(rect(13.6, 3.3, 15, 4.7));
    markings.add(new Translation2d[] {new Translation2d(3, 3), new Translation2d(3, 5)});
  }

  void course(Course course, boolean blocked) {
    if (blocked) box("Block", 7.00, 10, 7.15, 11.5);
    markings.add(rect(Course.WEST, Course.SOUTH, Course.EAST, Course.NORTH));
    for (var cone : Course.CONES) markings.add(circle(cone.x, cone.y, Course.CONE_RADIUS));
    if (course == null) return;
    var home = course.start();
    markings.add(circle(home.x, home.y, .10));
    markings.add(
        new Translation2d[] {
          new Translation2d(home.x + .35, home.y - .50),
          new Translation2d(home.x + .35, home.y + .50)
        });
    for (var g : course.gates()) {
      if (g.direction() == Course.Direction.TURN)
        markings.add(circle(g.point().x, g.point().y, .1));
    }
  }

  void checkStart(String id, Pose2d start) {
    arena.checkFootprint(
        id,
        new Pose(start.getX(), start.getY(), start.getRotation().getRadians()),
        Chassis.LENGTH,
        Chassis.WIDTH);
    for (var corner : outline(Chassis.LENGTH, Chassis.WIDTH, start)) {
      if (corner.getX() <= 0
          || corner.getX() >= length
          || corner.getY() <= 0
          || corner.getY() >= width) throw new IllegalArgumentException("保险杠超出场地 " + corner);
    }
  }

  static Translation2d[] outline(double length, double width, Pose2d pose) {
    var corners = rect(-length / 2, -width / 2, length / 2, width / 2);
    return Arrays.stream(corners)
        .map(c -> c.rotateBy(pose.getRotation()).plus(pose.getTranslation()))
        .toArray(Translation2d[]::new);
  }

  static Translation2d[] rect(double left, double bottom, double right, double top) {
    return new Translation2d[] {
      new Translation2d(left, bottom),
      new Translation2d(right, bottom),
      new Translation2d(right, top),
      new Translation2d(left, top),
      new Translation2d(left, bottom)
    };
  }

  void box(String id, double left, double bottom, double right, double top) {
    arena.box(id, new Pose((left + right) / 2, (top + bottom) / 2, 0), right - left, top - bottom);
    solids.add(rect(left, bottom, right, top));
  }

  void disk(String id, double x, double y, double radius) {
    arena.disk(id, new Point(x, y), radius);
    solids.add(circle(x, y, radius));
  }

  static Translation2d[] circle(double x, double y, double radius) {
    var circle = new Translation2d[41];
    for (int i = 0; i < 40; i++) {
      double a = 2 * Math.PI * i / 40;
      circle[i] = new Translation2d(x + radius * Math.cos(a), y + radius * Math.sin(a));
    }
    circle[40] = circle[0];
    return circle;
  }

  void publish(Field field) {
    if (field.getFieldLength() != length || field.getFieldWidth() != width)
      throw new IllegalArgumentException("视觉与碰撞场地尺寸不同");
    Logger.recordOutput("Simulation/Arena/Boundary", rect(0, 0, length, width));
    Logger.recordOutput(
        "Simulation/Arena/Tags",
        field.getTags().stream().map(t -> t.getPose()).toArray(Pose3d[]::new));
    publish("Solid", solids, 24);
    publish("Mark", markings, 12);
    Logger.recordOutput("Simulation/Arena/DefenderPose", new Pose2d[0]);
  }

  private static void publish(String key, List<Translation2d[]> layers, int size) {
    if (layers.size() > size) throw new IllegalStateException("请同步增加布局预留图层 " + key);
    for (int i = 0; i < size; i++) {
      Translation2d[] layer = new Translation2d[0];
      if (i < layers.size()) layer = layers.get(i);
      Logger.recordOutput("Simulation/Arena/" + key + i, layer);
    }
  }
}
