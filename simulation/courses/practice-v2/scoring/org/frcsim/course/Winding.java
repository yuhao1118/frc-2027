// 连续累加车心相对三根桩转过的角度。回到 S 时用一段短线闭合。
// 起点允许有摆放误差，先从标线 S 接到实际起点。穿过桩心时绕数无定义。
package org.frcsim.course;

import org.frcsim.course.Course.Point;

final class Winding {
  private final double[] radians = new double[Course.CONES.size()];
  private boolean invalid;

  Winding(Frame start) {
    for (int i = 0; i < radians.length; i++)
      radians[i] = angle(Course.CONES.get(i), Point.S.x, Point.S.y, start.x(), start.y());
  }

  void advance(Frame a, Frame b) {
    for (int i = 0; i < radians.length; i++)
      radians[i] += angle(Course.CONES.get(i), a.x(), a.y(), b.x(), b.y());
  }

  private double angle(Point cone, double x1, double y1, double x2, double y2) {
    double ax = x1 - cone.x;
    double ay = y1 - cone.y;
    double bx = x2 - cone.x;
    double by = y2 - cone.y;
    double cross = ax * by - ay * bx;
    double dot = ax * bx + ay * by;
    if (dot <= 0 && Math.abs(cross) < 1e-10) invalid = true;
    return Math.atan2(cross, dot);
  }

  int[] close(Frame p) {
    int[] result = new int[radians.length];
    for (int i = 0; i < radians.length; i++) {
      double end = angle(Course.CONES.get(i), p.x(), p.y(), Point.S.x, Point.S.y);
      result[i] = (int) Math.round((radians[i] + end) / (2 * Math.PI));
    }
    if (invalid) return new int[0];
    return result;
  }
}
