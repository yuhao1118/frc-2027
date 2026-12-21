// 赛道用的场地坐标样本，单位为秒、米、弧度。供整车子步和离线复盘共用。
// 朝向插值取最短转角，场地速度独立于朝向，允许车头不掉转就倒驶。
package org.frcsim.course;

import org.frcsim.course.Course.Point;

public record Frame(
    double time, double x, double y, double yaw, double vx, double vy, double omega) {
  public Frame {
    if (!Double.isFinite(time + x + y + yaw + vx + vy + omega))
      throw new IllegalArgumentException("赛道输入必须有限");
  }

  public double speed() {
    return Math.hypot(vx, vy);
  }

  public double distance(Point p) {
    return p.distance(x, y);
  }

  public static double angle(double a) {
    return Math.atan2(Math.sin(a), Math.cos(a));
  }

  public Frame between(Frame b, double u) {
    return new Frame(
        time + (b.time - time) * u,
        x + (b.x - x) * u,
        y + (b.y - y) * u,
        yaw + angle(b.yaw - yaw) * u,
        vx + (b.vx - vx) * u,
        vy + (b.vy - vy) * u,
        omega + (b.omega - omega) * u);
  }
}
