// 有向门的两边各留 3 cm。先插值记录真实穿线，再到另一侧确认，在线上反复抖动不计数。
// 只检查场地规定的有限线段，远处经过同一条无限延长线不算过门。
package org.frcsim.course;

import org.frcsim.course.Course.Direction;
import org.frcsim.course.Course.Point;

final class Section {
  record Pass(Point point, Direction direction, Frame frame) {}

  private final Point point;
  private final boolean vertical;
  private final double offset;
  private final double halfWidth;
  private int side;
  private Frame crossing;

  Section(Point point, boolean vertical, double offset, double halfWidth, Frame initial) {
    this.point = point;
    this.vertical = vertical;
    this.offset = offset;
    this.halfWidth = halfWidth;
    side = side(distance(initial));
  }

  private double distance(Frame p) {
    if (vertical) return p.x() - point.x - offset;
    return p.y() - point.y - offset;
  }

  private static int side(double d) {
    if (d <= -.03) return -1;
    if (d >= .03) return 1;
    return 0;
  }

  Pass observe(Frame a, Frame b) {
    double from = distance(a);
    double to = distance(b);
    if (from * side >= 0 && to * side < 0) crossing = a.between(b, from / (from - to));
    int reached = side(to);
    if (reached == 0) return null;
    Frame hit = crossing;
    crossing = null;
    int before = side;
    side = reached;
    if (before == reached || hit == null) return null;
    Direction direction;
    if (vertical) {
      if (Math.abs(hit.y() - point.y) > halfWidth) return null;
      direction = Direction.EAST;
      if (reached < 0) direction = Direction.WEST;
    } else {
      if (Math.abs(hit.x() - point.x) > halfWidth) return null;
      direction = Direction.NORTH;
      if (reached < 0) direction = Direction.SOUTH;
    }
    return new Pass(point, direction, hit);
  }
}
