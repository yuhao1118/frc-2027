// 有限宽度的双向直坡。沿局部 X 上下坡，沿 Y 方向拉伸，两端竖直。
// 轮缘用圆截面到有限面的最近点，车底长方体共用同一组面和棱。
package org.frcsim;

import java.util.List;
import org.frcsim.Arena.Pose;
import org.frcsim.Vector3.Axes;

public final class Ramp {
  // 接触面可组合。例如直面的下边同时属于坡口和斜面。
  public static final int FLOOR = 1;
  public static final int LIP = 2;
  public static final int SLOPE = 4;
  public static final int CREST = 8;
  public static final int SIDE = 16;

  record Touch(Vector3 point, Vector3 normal, double gap, int faces) {}

  record Plane(Vector3 normal, double offset, int face) {
    double distance(Vector3 point) {
      return point.dot(normal) - offset;
    }
  }

  private final Pose pose;
  private final double halfLength;
  private final double halfWidth;
  private final double lip;
  private final double height;
  private final double halfCrest;
  private final Vector3 center;
  private final Axes axes;
  private final Vector3[] profile;
  final List<Plane> planes;
  final List<Vector3> edgeDirections;
  final Vector3[] corners;

  /** 坡口和顶面高度从地毯起算，坡角用弧度。封顶宽度从纵剖面求出。 */
  public Ramp(Pose pose, double length, double width, double lip, double height, double angle) {
    if (!(length > 0
            && width > 0
            && angle > 0
            && angle < Math.PI / 2
            && lip >= 0
            && lip < height
            && height <= lip + length / 2 * Math.tan(angle))
        || !Double.isFinite(length + width + height)) {
      throw new IllegalArgumentException("坡面尺寸无效，检查坡长、坡宽、坡口、顶高和坡角");
    }
    this.pose = pose;
    halfLength = length / 2;
    halfWidth = width / 2;
    this.lip = lip;
    this.height = height;
    halfCrest = Math.max(0, halfLength - (height - lip) / Math.tan(angle));
    center = new Vector3(pose.x(), pose.y(), 0);
    axes = Axes.of(pose.yaw(), 0, 0);
    var f = axes.front();
    var l = axes.left();
    double s = Math.sin(angle);
    double c = Math.cos(angle);
    double incline = halfLength * s + lip * c;
    planes =
        List.of(
            plane(Vector3.UP, height, CREST),
            plane(axes.rotate(-s, 0, c), incline, SLOPE),
            plane(axes.rotate(s, 0, c), incline, SLOPE),
            plane(f, halfLength, LIP),
            plane(f.times(-1), halfLength, LIP),
            plane(l, halfWidth, SIDE),
            plane(l.times(-1), halfWidth, SIDE),
            plane(Vector3.UP.times(-1), 0, FLOOR));
    edgeDirections = List.of(f, l, Vector3.UP, axes.rotate(c, 0, s), axes.rotate(c, 0, -s));
    profile =
        new Vector3[] {
          new Vector3(-halfLength, 0, 0), new Vector3(-halfLength, 0, lip),
          new Vector3(-halfCrest, 0, height), new Vector3(halfCrest, 0, height),
          new Vector3(halfLength, 0, lip), new Vector3(halfLength, 0, 0)
        };
    corners = new Vector3[2 * profile.length];
    for (int i = 0; i < profile.length; i++) {
      var p = profile[i];
      corners[i] = center.plus(axes.rotate(p.x(), -halfWidth, p.z()));
      corners[i + profile.length] = center.plus(axes.rotate(p.x(), halfWidth, p.z()));
    }
  }

  public Pose pose() {
    return pose;
  }

  public double length() {
    return 2 * halfLength;
  }

  public double width() {
    return 2 * halfWidth;
  }

  public double crestLength() {
    return 2 * halfCrest;
  }

  private Plane plane(Vector3 normal, double extent, int face) {
    return new Plane(normal, normal.dot(center) + extent, face);
  }

  boolean near(Vector3 point, double margin) {
    var p = point.minus(center);
    return Math.abs(p.dot(axes.front())) <= halfLength + margin
        && Math.abs(p.dot(axes.left())) <= halfWidth + margin
        && p.z() <= height + margin;
  }

  /** 凸坡沿任意分离轴的最远投影，侧棱与车底棱相交时也适用。 */
  double extent(Vector3 axis) {
    double x = Math.abs(axis.dot(axes.front()));
    double y = Math.abs(axis.dot(axes.left()));
    double end = x * halfLength + Math.max(0, axis.z() * lip);
    double top = x * halfCrest + axis.z() * height;
    return center.dot(axis) + y * halfWidth + Math.max(end, top);
  }

  int faces(Vector3 point) {
    int result = 0;
    for (var plane : planes) {
      if (Math.abs(plane.distance(point)) < 1e-6) result |= plane.face();
    }
    return result;
  }

  Touch wheel(Vector3 hub, double radius) {
    var local = axes.local(hub.minus(center));
    var p = new Vector3(local.x(), 0, local.z());
    var nearest = Vector3.ZERO;
    double best = Double.POSITIVE_INFINITY;
    boolean inside = true;
    for (int i = 0; i < profile.length; i++) {
      var a = profile[i];
      var edge = profile[(i + 1) % profile.length].minus(a);
      double length2 = edge.dot(edge);
      if (length2 == 0) continue;
      var relative = p.minus(a);
      if (edge.x() * relative.z() > edge.z() * relative.x()) inside = false;
      double t = Math.clamp(relative.dot(edge) / length2, 0, 1);
      var foot = a.plus(edge.times(t));
      var offset = p.minus(foot);
      double distance = offset.dot(offset);
      if (distance < best) {
        nearest = foot;
        best = distance;
      }
    }
    double side = Math.clamp(local.y(), -halfWidth, halfWidth);
    if (inside) {
      if (side == local.y()) {
        // 轮心已穿入时仍返回最近的向外法向，交给上层记录无效步。
        Plane closest = planes.getFirst();
        for (var plane : planes) {
          if (plane.distance(hub) > closest.distance(hub)) closest = plane;
        }
        double penetration = closest.distance(hub);
        var surface = hub.minus(closest.normal().times(penetration));
        return new Touch(surface, closest.normal(), penetration - radius, faces(surface));
      }
      nearest = p;
    }
    var foot = center.plus(axes.rotate(nearest.x(), side, nearest.z()));
    var offset = hub.minus(foot);
    double distance = offset.length();
    if (distance < 1e-12) return new Touch(foot, Vector3.UP, -radius, faces(foot));
    return new Touch(foot, offset.times(1 / distance), distance - radius, faces(foot));
  }
}
