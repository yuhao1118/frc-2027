// 依据蓝方坐标在同一处定义碰撞实体和 AdvantageScope 轮廓。
// 标线只绘制，直坡单独登记以承载车轮和车底。所有摆位按旋转后的完整保险杠检查。
package layout;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Point;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.Ramp;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

public final class ArenaLayout {
  private final MujocoWorld arena;
  private final double length;
  private final double width;
  private final List<Translation2d[]> solids = new ArrayList<>();
  private final List<Translation2d[]> markings = new ArrayList<>();
  private Translation3d[] rampOutline = new Translation3d[0];

  public ArenaLayout(double length, double width, MujocoWorld arena) {
    this.arena = arena;
    this.length = length;
    this.width = width;
  }

  public void perimeter() {
    arena.box("West", new Pose(-.1, width / 2, 0), .2, width + .4);
    arena.box("East", new Pose(length + .1, width / 2, 0), .2, width + .4);
    arena.box("South", new Pose(length / 2, -.1, 0), length, .2);
    arena.box("North", new Pose(length / 2, width + .1, 0), length, .2);
  }

  public void ramp(String name, Ramp ramp) {
    arena.ramp(name, ramp);
    rampOutline = outline(ramp);
    double x = ramp.pose().x();
    double y = ramp.pose().y();

    markings.add(
        rect(
            x - ramp.length() / 2,
            y - ramp.width() / 2,
            x + ramp.length() / 2,
            y + ramp.width() / 2));
  }

  public void markCircle(double x, double y, double radius) {
    markings.add(circle(x, y, radius));
  }

  public void markLine(double x, double bottom, double top) {
    markings.add(new Translation2d[] {new Translation2d(x, bottom), new Translation2d(x, top)});
  }

  public void checkStart(String id, Pose2d start, double bumperLength, double bumperWidth) {
    arena.checkFootprint(
        id,
        new Pose(start.getX(), start.getY(), start.getRotation().getRadians()),
        bumperLength,
        bumperWidth);

    for (var corner : outline(bumperLength, bumperWidth, start)) {
      if (corner.getX() <= 0
          || corner.getX() >= length
          || corner.getY() <= 0
          || corner.getY() >= width) {
        throw new IllegalArgumentException("保险杠超出场地 " + corner);
      }
    }
  }

  public Translation2d[] boundary() {
    return rect(0, 0, length, width);
  }

  public List<Translation2d[]> solids() {
    return List.copyOf(solids);
  }

  public List<Translation2d[]> markings() {
    return List.copyOf(markings);
  }

  public Translation3d[] rampOutline() {
    return rampOutline.clone();
  }

  public static Translation2d[] outline(double length, double width, Pose2d pose) {
    var corners = rect(-length / 2, -width / 2, length / 2, width / 2);
    return Arrays.stream(corners)
        .map(c -> c.rotateBy(pose.getRotation()).plus(pose.getTranslation()))
        .toArray(Translation2d[]::new);
  }

  public static Translation2d[] rect(double left, double bottom, double right, double top) {
    return new Translation2d[] {
      new Translation2d(left, bottom),
      new Translation2d(right, bottom),
      new Translation2d(right, top),
      new Translation2d(left, top),
      new Translation2d(left, bottom)
    };
  }

  public void box(String id, double left, double bottom, double right, double top) {
    arena.box(id, new Pose((left + right) / 2, (top + bottom) / 2, 0), right - left, top - bottom);
    solids.add(rect(left, bottom, right, top));
  }

  public void mark(double left, double bottom, double right, double top) {
    markings.add(rect(left, bottom, right, top));
  }

  public void square(String id, Pose2d center, double side) {
    arena.box(
        id, new Pose(center.getX(), center.getY(), center.getRotation().getRadians()), side, side);
    solids.add(outline(side, side, center));
  }

  public void corner(String id, double x, double y, double dx, double dy) {
    polygon(
        id, new Translation2d(x, y), new Translation2d(x + dx, y), new Translation2d(x, y + dy));
  }

  // 以同一份逆时针顶点生成刚体和闭合显示线。镜像墙的绕序相反。
  public void polygon(String id, Translation2d... vertices) {
    double area = 0;

    for (int i = 0; i < vertices.length; i++) {
      var a = vertices[i];
      var b = vertices[(i + 1) % vertices.length];
      area += a.getX() * b.getY() - a.getY() * b.getX();
    }

    var ordered = Arrays.asList(vertices);

    if (area < 0) {
      ordered = ordered.reversed();
    }

    arena.polygon(id, ordered.stream().map(p -> new Point(p.getX(), p.getY())).toList());
    var line = ordered.toArray(new Translation2d[ordered.size() + 1]);
    line[ordered.size()] = ordered.getFirst();
    solids.add(line);
  }

  public void disk(String id, double x, double y, double radius) {
    arena.disk(id, new Point(x, y), radius);
    solids.add(circle(x, y, radius));
  }

  private static Translation2d[] circle(double x, double y, double radius) {
    var circle = new Translation2d[41];

    for (int i = 0; i < 40; i++) {
      double a = 2 * Math.PI * i / 40;
      circle[i] = new Translation2d(x + radius * Math.cos(a), y + radius * Math.sin(a));
    }

    circle[40] = circle[0];
    return circle;
  }

  // 缺少 3D 场地资产时，沿两端剖面和坡顶画一条连续折线，平面占地另见 Mark0。
  private static Translation3d[] outline(Ramp ramp) {
    var line = new ArrayList<Translation3d>();
    double west = ramp.pose().x() - ramp.length() / 2;
    double east = ramp.pose().x() + ramp.length() / 2;

    for (double y :
        List.of(ramp.pose().y() - ramp.width() / 2, ramp.pose().y() + ramp.width() / 2)) {
      var top = new Translation3d(ramp.pose().x() - ramp.halfCrest(), y, ramp.height());
      line.add(top);
      line.add(new Translation3d(west, y, ramp.lip()));
      line.add(new Translation3d(west, y, 0));
      line.add(new Translation3d(east, y, 0));
      line.add(new Translation3d(east, y, ramp.lip()));
      line.add(new Translation3d(ramp.pose().x() + ramp.halfCrest(), y, ramp.height()));
      line.add(top);
    }

    return line.toArray(Translation3d[]::new);
  }
}
