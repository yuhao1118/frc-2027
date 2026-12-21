// 对旋转矩形逐段查桩底和边线。距离变化不超过平移加最远车角的转动弧长。
// 用这个上界排除不可能接触的区间，临界处再细分，避免两帧之间擦桩漏报。
package org.frcsim.course;

import org.frcsim.course.Course.Bounds;
import org.frcsim.course.Course.Point;

public final class Footprint {
  private final Bounds bounds;
  private final double halfLength;
  private final double halfWidth;
  private final double reach;
  private final double[] gaps = new double[Course.CONES.size()];
  private double edge;
  private int touches;
  private Frame lastTouch;
  private int touching;
  private int observed;
  private double closest = Double.POSITIVE_INFINITY;
  private double boundary = Double.POSITIVE_INFINITY;

  public Footprint(Course course, double length, double width) {
    bounds = course.bounds();
    if (!(length > 0 && width > 0 && Double.isFinite(length + width)))
      throw new IllegalArgumentException("无效保险杠尺寸");
    halfLength = length / 2;
    halfWidth = width / 2;
    reach = Math.hypot(halfLength, halfWidth);
  }

  public void sweep(Frame from, Frame to) {
    observed = 0;
    check(from);
    double travel =
        Math.hypot(to.x() - from.x(), to.y() - from.y())
            + reach * Math.abs(Frame.angle(to.yaw() - from.yaw()));
    sweep(from, to, travel);
  }

  // gaps 和 edge 总是暂存上一次最右端的值。递归先左后右，离开后再次碰到会重新计数。
  private void sweep(Frame a, Frame b, double travel) {
    boolean certain = Math.abs(edge) > travel;
    for (double gap : gaps) certain &= Math.abs(gap) > travel;
    if (travel <= .000001 || (certain && travel <= .004)) {
      check(b);
      return;
    }
    Frame mid = a.between(b, .5);
    sweep(a, mid, travel / 2);
    sweep(mid, b, travel / 2);
  }

  private void check(Frame p) {
    double c = Math.cos(p.yaw());
    double s = Math.sin(p.yaw());
    double dx = Math.abs(c) * halfLength + Math.abs(s) * halfWidth;
    double dy = Math.abs(s) * halfLength + Math.abs(c) * halfWidth;
    edge =
        Math.min(
            Math.min(p.x() - bounds.west(), bounds.east() - p.x()) - dx,
            Math.min(p.y() - bounds.south(), bounds.north() - p.y()) - dy);
    boundary = Math.min(boundary, edge);
    int mask = 0;
    for (int i = 0; i < gaps.length; i++) {
      Point cone = Course.CONES.get(i);
      double x = cone.x - p.x();
      double y = cone.y - p.y();
      double rx = Math.max(Math.abs(x * c + y * s) - halfLength, 0);
      double ry = Math.max(Math.abs(y * c - x * s) - halfWidth, 0);
      gaps[i] = Math.hypot(rx, ry) - Course.CONE_RADIUS;
      closest = Math.min(closest, gaps[i]);
      if (gaps[i] <= 1e-9) mask |= 1 << i;
    }
    int arrivals = mask & ~touching;
    if (arrivals != 0) lastTouch = p;
    touches += Integer.bitCount(arrivals);
    touching = mask;
    observed |= mask;
  }

  public int observedCones() {
    return observed;
  }

  public Frame lastTouch() {
    return lastTouch;
  }

  public int touches() {
    return touches;
  }

  public double clearance() {
    return closest;
  }

  public double boundary() {
    return boundary;
  }
}
