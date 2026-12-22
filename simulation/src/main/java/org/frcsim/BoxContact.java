// 硬件和凸坡的接触查询。先用双方的面法向和棱叉积找分离轴，再沿该轴移到相切位置。
// 把两边的棱分别裁到对方内部，能找到横跨坡脊的梁中段，也能保留整条边的支撑。
package org.frcsim;

import java.util.ArrayList;
import java.util.List;
import org.frcsim.ChassisSpec.Part;
import org.frcsim.Ramp.Plane;
import org.frcsim.Ramp.Touch;
import org.frcsim.Vector3.Axes;

final class BoxContact {
  private final Vector3 center;
  private final Vector3[] axes;
  private final double[] sizes;
  private Vector3 normal;
  private double gap;

  BoxContact(Part part, Vector3 origin, Axes basis) {
    center = origin.plus(basis.rotate(part.x(), part.y(), part.bottom() + part.thickness() / 2));
    axes = new Vector3[] {basis.front(), basis.left(), basis.up()};
    sizes = new double[] {part.length() / 2, part.width() / 2, part.thickness() / 2};
  }

  private double extent(Vector3 axis) {
    return Math.abs(axes[0].dot(axis)) * sizes[0]
        + Math.abs(axes[1].dot(axis)) * sizes[1]
        + Math.abs(axes[2].dot(axis)) * sizes[2];
  }

  Vector3 center() {
    return center;
  }

  Vector3 normal() {
    return normal;
  }

  double radius() {
    return sizes[0] + sizes[1] + sizes[2];
  }

  double floorGap() {
    return center.z() - extent(Vector3.UP);
  }

  private Vector3 corner(int bits) {
    var point = center;
    for (int i = 0; i < 3; i++) {
      double shift = sizes[i];
      if ((bits & (1 << i)) == 0) shift = -shift;
      point = point.plus(axes[i].times(shift));
    }
    return point;
  }

  List<Touch> floor(double skin) {
    var contacts = new ArrayList<Touch>(4);
    for (int i = 0; i < 8; i++) {
      var v = corner(i);
      if (v.z() <= skin)
        contacts.add(new Touch(new Vector3(v.x(), v.y(), 0), Vector3.UP, v.z(), Ramp.FLOOR));
    }
    return contacts;
  }

  double separation(Ramp ramp) {
    gap = Double.NEGATIVE_INFINITY;
    for (var plane : ramp.planes) {
      test(plane.normal(), plane.distance(center) - extent(plane.normal()));
    }
    for (var axis : axes) {
      testBoth(ramp, axis);
      for (var edge : ramp.edgeDirections) {
        var cross = axis.cross(edge);
        double length = cross.length();
        if (length > 1e-9) testBoth(ramp, cross.times(1 / length));
      }
    }
    return gap;
  }

  /** 分离轴给出的正间隙是下界。两个角斜对时，求真实最近点，避免少报车底余量。 */
  double clearance(Ramp ramp, double current) {
    if (gap <= 0 || gap >= current) return Math.min(gap, current);
    double nearest = current;
    for (var v : ramp.corners) {
      var offset = v.minus(center);
      double squared = 0;
      for (int i = 0; i < 3; i++) {
        double excess = Math.max(0, Math.abs(offset.dot(axes[i])) - sizes[i]);
        squared += excess * excess;
      }
      nearest = Math.min(nearest, Math.sqrt(squared));
      if (nearest <= gap + 1e-9) return nearest;
    }
    var vertices = new Vector3[8];
    for (int i = 0; i < vertices.length; i++) {
      vertices[i] = corner(i);
      nearest = Math.min(nearest, ramp.wheel(vertices[i], 0).gap());
      if (nearest <= gap + 1e-9) return nearest;
    }
    // 两条棱的最近点若在端点，已经由上面的顶点测试覆盖。
    int half = ramp.corners.length / 2;
    for (int i = 0; i < vertices.length; i++) {
      for (int bit = 1; bit <= 4; bit *= 2) {
        if ((i & bit) != 0) continue;
        var a = vertices[i];
        var u = vertices[i | bit].minus(a);
        for (int j = 0; j < half; j++) {
          int next = (j + 1) % half;
          nearest = Math.min(nearest, edgeGap(a, u, ramp.corners[j], ramp.corners[next]));
          nearest =
              Math.min(nearest, edgeGap(a, u, ramp.corners[half + j], ramp.corners[half + next]));
          nearest = Math.min(nearest, edgeGap(a, u, ramp.corners[j], ramp.corners[half + j]));
        }
        if (nearest <= gap + 1e-9) return nearest;
      }
    }
    return nearest;
  }

  private static double edgeGap(Vector3 a, Vector3 u, Vector3 b, Vector3 end) {
    var v = end.minus(b);
    var n = u.cross(v);
    double scale = n.dot(n);
    if (scale < 1e-20) return Double.POSITIVE_INFINITY;
    var delta = b.minus(a);
    double t = delta.cross(v).dot(n);
    double s = delta.cross(u).dot(n);
    if (t < 0 || t > scale || s < 0 || s > scale) return Double.POSITIVE_INFINITY;
    return Math.abs(n.dot(delta)) / Math.sqrt(scale);
  }

  private void testBoth(Ramp ramp, Vector3 axis) {
    double length = extent(axis);
    var opposite = axis.times(-1);
    test(axis, center.dot(axis) - length - ramp.extent(axis));
    test(opposite, center.dot(opposite) - length - ramp.extent(opposite));
  }

  private void test(Vector3 axis, double distance) {
    if (distance > gap + 1e-10) {
      gap = distance;
      normal = axis;
    }
  }

  /** 同一条棱的两个端点可能只相差几微米。保留近邻并分别计算净空，避免轮流翘起。 */
  List<Touch> patch(Ramp ramp) {
    var contacts = new ArrayList<Touch>(4);
    section(ramp, 0, contacts);
    if (gap < .00015) section(ramp, .00015, contacts);
    return contacts;
  }

  private void section(Ramp ramp, double depth, List<Touch> contacts) {
    var shift = normal.times(-gap - depth);
    var points = new ArrayList<Vector3>(4);
    var box = new ArrayList<Plane>(6);
    for (int i = 0; i < 3; i++) {
      double position = center.plus(shift).dot(axes[i]);
      box.add(new Plane(axes[i], position + sizes[i], 0));
      box.add(new Plane(axes[i].times(-1), -position + sizes[i], 0));
    }
    var corners = new Vector3[8];
    for (int i = 0; i < corners.length; i++) corners[i] = corner(i).plus(shift);
    for (int i = 0; i < corners.length; i++) {
      for (int bit = 1; bit <= 4; bit *= 2) {
        if ((i & bit) == 0) clip(corners[i], corners[i | bit], ramp.planes, points);
      }
    }
    int count = ramp.corners.length / 2;
    for (int i = 0; i < count; i++) {
      int next = (i + 1) % count;
      clip(ramp.corners[i], ramp.corners[next], box, points);
      clip(ramp.corners[count + i], ramp.corners[count + next], box, points);
      clip(ramp.corners[i], ramp.corners[count + i], box, points);
    }
    for (var p : points) {
      var surface = p;
      double distance = gap;
      if (depth > 0) {
        // 第二次裁剪只找临近的棱。沿分离轴还原两侧真实表面，裁剪产生的边界点不参与承重。
        double rise = exit(p, normal, ramp.planes);
        double sink = exit(p, normal.times(-1), box);
        if (rise + sink < 1e-8) continue;
        surface = p.plus(normal.times(rise));
        distance += depth - rise - sink;
      }
      boolean duplicate = false;
      for (var contact : contacts) {
        if (contact.point().minus(surface).length() < 1e-5) duplicate = true;
      }
      if (!duplicate) contacts.add(new Touch(surface, normal, distance, ramp.faces(surface)));
    }
  }

  private static double exit(Vector3 p, Vector3 axis, List<Plane> planes) {
    double travel = Double.POSITIVE_INFINITY;
    for (var plane : planes) {
      double speed = plane.normal().dot(axis);
      if (speed > 1e-8) travel = Math.min(travel, -plane.distance(p) / speed);
    }
    return Math.max(0, travel);
  }

  private static void clip(Vector3 a, Vector3 b, List<Plane> planes, List<Vector3> points) {
    double from = 0;
    double to = 1;
    for (var plane : planes) {
      double da = plane.distance(a);
      double db = plane.distance(b);
      if (da <= 1e-9 && db <= 1e-9) continue;
      if (da > 1e-9 && db > 1e-9) return;
      double t = Math.clamp(da / (da - db), 0, 1);
      if (da > 1e-9) from = Math.max(from, t);
      else to = Math.min(to, t);
      if (from > to + 1e-8) return;
    }
    var edge = b.minus(a);
    addDistinct(points, a.plus(edge.times(from)));
    addDistinct(points, a.plus(edge.times(to)));
  }

  private static void addDistinct(List<Vector3> points, Vector3 contact) {
    for (var point : points) {
      if (point.minus(contact).length() < 1e-6) return;
    }
    points.add(contact);
  }
}
