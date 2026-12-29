// 只在摆场时检查车辆、坡道和固定物体有没有重叠。场内凸轮廓按投影分离。
// 运行中不再做平面判断。车辆在不同高度能否相碰由 MuJoCo 处理。
package org.frcsim.physics;

import java.util.ArrayList;
import java.util.List;
import org.frcsim.physics.MujocoWorld.Point;
import org.frcsim.physics.MujocoWorld.Pose;

record Footprint(List<Point> points, double radius) {
  static Footprint box(Pose pose, double length, double width) {
    double c = Math.cos(pose.yaw()), s = Math.sin(pose.yaw());
    var corners = new ArrayList<Point>(4);

    for (int i = 0; i < 4; i++) {
      double x = length / 2;

      if (i == 0 || i == 3) {
        x = -x;
      }

      double y = width / 2;

      if (i < 2) {
        y = -y;
      }

      corners.add(new Point(pose.x() + c * x - s * y, pose.y() + s * x + c * y));
    }

    return new Footprint(corners, 0);
  }

  boolean overlaps(Footprint other) {
    return !separates(other) && !other.separates(this);
  }

  // 凸多边形沿各边的法向找分离轴。圆没有边，还要检查圆心到对方各顶点的方向。
  private boolean separates(Footprint other) {
    var previous = points.getLast();

    for (var p : points) {
      if (radius > 0) {
        for (var q : other.points) {
          if (apart(other, q.x() - p.x(), q.y() - p.y())) {
            return true;
          }
        }
      } else if (apart(other, p.y() - previous.y(), previous.x() - p.x())) {
        return true;
      }

      previous = p;
    }

    return false;
  }

  private boolean apart(Footprint other, double x, double y) {
    if (x == 0 && y == 0) {
      return false;
    }

    // 投影轴没有归一化，圆的半径也要乘轴长，才能和顶点的投影比较。
    double extra = (radius + other.radius) * Math.hypot(x, y);
    return max(x, y) + other.max(-x, -y) + extra < 0 || max(-x, -y) + other.max(x, y) + extra < 0;
  }

  private double max(double x, double y) {
    double value = Double.NEGATIVE_INFINITY;

    for (var p : points) {
      value = Math.max(value, x * p.x() + y * p.y());
    }

    return value;
  }
}
