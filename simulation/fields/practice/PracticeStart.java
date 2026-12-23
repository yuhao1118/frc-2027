// 综合练习场的三个摆车点。蓝方左下角为原点，单位为米。
// 点名只用于开局摆车，机器人可以从任何位置出发。自动轨迹和跟随参数随各车部署。
package practice;

import practice.Practice.Point;

public enum PracticeStart {
  DOUBLE_EIGHT("double-eight", 4, 4),
  SPRINT("sprint", 2, 1),
  SLALOM("slalom", 1, 5);

  private final String id;
  private final Point start;

  PracticeStart(String id, double x, double y) {
    this.id = id;
    start = new Point(x, y);
  }

  public String id() {
    return id;
  }

  public Point start() {
    return start;
  }

  public static PracticeStart named(String name) {
    for (var course : values()) if (course.id.equals(name)) return course;
    throw new IllegalArgumentException("摆位需要 course=double-eight、sprint 或 slalom，实际为 " + name);
  }
}
