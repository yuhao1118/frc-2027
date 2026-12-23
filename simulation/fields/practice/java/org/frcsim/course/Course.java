// 综合练习场的三个摆车点、软桩和可见标线。蓝方左下角为原点，单位为米。
// 点名只用于开局摆车，机器人可以从任何位置出发。自动轨迹和跟随参数随各车部署。
package org.frcsim.course;

import java.util.List;

public enum Course {
  DOUBLE_EIGHT("double-eight", 4, 4),
  SPRINT("sprint", 2, 1),
  SLALOM("slalom", 1, 5);

  public static final String VERSION = "practice-v3";
  public static final double LENGTH = 16.518;
  public static final double WIDTH = 8.043;

  public record Bounds(double west, double south, double east, double north) {}

  public record Point(double x, double y) {}

  public static final Bounds CONE_ZONE = new Bounds(.25, 3, 7.75, 7);
  public static final Bounds STRAIGHT = new Bounds(.25, .10, 16.25, 1.90);
  public static final double CONE_RADIUS = .12;
  public static final List<Point> CONES =
      List.of(new Point(2, 5), new Point(4, 5), new Point(6, 5));

  private final String id;
  private final Point start;

  Course(String id, double x, double y) {
    this.id = id;
    start = new Point(x, y);
  }

  public String id() {
    return id;
  }

  public Point start() {
    return start;
  }

  public static Course named(String name) {
    for (var course : values()) if (course.id.equals(name)) return course;
    throw new IllegalArgumentException("摆位需要 course=double-eight、sprint 或 slalom，实际为 " + name);
  }
}
