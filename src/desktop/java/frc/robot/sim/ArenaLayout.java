// 依据蓝方坐标在同一处定义碰撞实体和 AdvantageScope 轮廓。
// 标线只绘制，直坡单独登记以承载车轮和车底。所有摆位按旋转后的完整保险杠检查。
package frc.robot.sim;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.frcsim.Arena;
import org.frcsim.Arena.Point;
import org.frcsim.Arena.Pose;
import org.frcsim.Ramp;
import org.frcsim.course.Course;
import org.frcsim.course.Obstacles;
import org.frcsim.course.Obstacles.Bump;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

final class ArenaLayout {
  private final Arena arena;
  private final double length;
  private final double width;
  private final List<Translation2d[]> solids = new ArrayList<>();
  private final List<Translation2d[]> markings = new ArrayList<>();
  private Translation3d[] rampOutline = new Translation3d[0];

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

  void practice(boolean blocked) {
    perimeter();
    var island = Obstacles.ISLAND;
    box("Island", island.west(), island.south(), island.east(), island.north());
    for (var post : Obstacles.POSTS) disk(post.name(), post.x(), post.y(), post.radius());
    if (blocked) box("Block", 3.15, 1.1, 3.3, 2.9);
    var bump = Obstacles.BUMP;
    var ramp =
        new Ramp(
            new Pose(bump.x(), bump.y(), 0),
            bump.length(),
            bump.width(),
            bump.lip(),
            bump.height(),
            bump.angle());
    arena.ramp("Bump", ramp);
    rampOutline = outline(ramp, bump);
    markings.add(
        rect(
            bump.x() - bump.length() / 2,
            bump.y() - bump.width() / 2,
            bump.x() + bump.length() / 2,
            bump.y() + bump.width() / 2));
    for (var area : List.of(Obstacles.PARK, Course.CONE_ZONE, Course.STRAIGHT))
      markings.add(rect(area.west(), area.south(), area.east(), area.north()));
    markings.add(
        new Translation2d[] {
          new Translation2d(Obstacles.START_X, 3), new Translation2d(Obstacles.START_X, 5)
        });
  }

  void course(Course course, boolean blocked) {
    if (blocked) box("Block", 5, .25, 5.15, 1.75);
    for (var cone : Course.CONES) markings.add(circle(cone.x, cone.y, Course.CONE_RADIUS));
    if (course == null) return;
    var home = course.start();
    markings.add(circle(home.x, home.y, .10));
    if (course.finishDirection() == Course.Direction.NORTH)
      markings.add(
          new Translation2d[] {
            new Translation2d(home.x - .5, home.y - .35),
            new Translation2d(home.x + .5, home.y - .35)
          });
    else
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

  void checkStart(String id, Pose2d start, Pose... others) {
    arena.checkFootprint(
        id,
        new Pose(start.getX(), start.getY(), start.getRotation().getRadians()),
        Chassis.LENGTH,
        Chassis.WIDTH,
        others);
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

  void mark(double left, double bottom, double right, double top) {
    markings.add(rect(left, bottom, right, top));
  }

  void square(String id, Pose2d center, double side) {
    arena.box(
        id, new Pose(center.getX(), center.getY(), center.getRotation().getRadians()), side, side);
    solids.add(outline(side, side, center));
  }

  void corner(String id, double x, double y, double dx, double dy) {
    polygon(
        id, new Translation2d(x, y), new Translation2d(x + dx, y), new Translation2d(x, y + dy));
  }

  // 以同一份逆时针顶点生成刚体和闭合显示线。镜像墙的绕序相反。
  void polygon(String id, Translation2d... vertices) {
    double area = 0;
    for (int i = 0; i < vertices.length; i++) {
      var a = vertices[i];
      var b = vertices[(i + 1) % vertices.length];
      area += a.getX() * b.getY() - a.getY() * b.getX();
    }
    var ordered = Arrays.asList(vertices);
    if (area < 0) ordered = ordered.reversed();
    arena.polygon(id, ordered.stream().map(p -> new Point(p.getX(), p.getY())).toList());
    var line = ordered.toArray(new Translation2d[ordered.size() + 1]);
    line[ordered.size()] = ordered.getFirst();
    solids.add(line);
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

  // 缺少 3D 场地资产时，沿两端剖面和坡顶画一条连续折线，平面占地另见 Mark0。
  private static Translation3d[] outline(Ramp ramp, Bump bump) {
    var line = new ArrayList<Translation3d>();
    double west = bump.x() - ramp.length() / 2;
    double east = bump.x() + ramp.length() / 2;
    for (double y : List.of(bump.y() - ramp.width() / 2, bump.y() + ramp.width() / 2)) {
      var top = new Translation3d(bump.x() - ramp.crestLength() / 2, y, bump.height());
      line.add(top);
      line.add(new Translation3d(west, y, bump.lip()));
      line.add(new Translation3d(west, y, 0));
      line.add(new Translation3d(east, y, 0));
      line.add(new Translation3d(east, y, bump.lip()));
      line.add(new Translation3d(bump.x() + ramp.crestLength() / 2, y, bump.height()));
      line.add(top);
    }
    return line.toArray(Translation3d[]::new);
  }

  void publish(Field field) {
    if (field.getFieldLength() != length || field.getFieldWidth() != width)
      throw new IllegalArgumentException("视觉与碰撞场地尺寸不同");
    Logger.recordOutput("Simulation/Arena/Boundary", rect(0, 0, length, width));
    Logger.recordOutput(
        "Simulation/Arena/Tags",
        field.getTags().stream().map(t -> t.getPose()).toArray(Pose3d[]::new));
    Logger.recordOutput(
        "Simulation/Arena/TagIds", field.getTags().stream().mapToInt(t -> t.getID()).toArray());
    publish("Solid", solids, 24);
    publish("Mark", markings, 12);
    Logger.recordOutput("Simulation/Arena/RampOutline", rampOutline);
    Logger.recordOutput("Simulation/Arena/DefenderPose", new Pose2d[0]);
    Logger.recordOutput("Simulation/Arena/DefenderPose3d", new Pose3d[0]);
    Logger.recordOutput("Simulation/Arena/DefenderBumper", new Translation2d[0]);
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
