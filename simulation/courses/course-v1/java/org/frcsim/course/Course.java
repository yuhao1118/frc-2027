// course-v1 的标线与过门顺序，只依赖 Java。以蓝方左下角为原点，单位为米。
// 方向是车心穿过截面的方向，车头角单独指定。门表独立于轨迹求解与控制器。
package org.frcsim.course;

import java.util.List;

public enum Course {
  DOUBLE_EIGHT(
      "double-eight",
      Point.S,
      through(Point.H, Direction.NORTH),
      through(Point.AN, Direction.WEST),
      through(Point.L, Direction.SOUTH),
      through(Point.AS, Direction.EAST),
      through(Point.H, Direction.NORTH),
      through(Point.BN, Direction.EAST),
      through(Point.J, Direction.SOUTH),
      through(Point.S, Direction.WEST),
      through(Point.H, Direction.NORTH),
      through(Point.BN, Direction.EAST),
      through(Point.J, Direction.SOUTH),
      through(Point.CS, Direction.EAST),
      through(Point.R, Direction.NORTH),
      through(Point.CN, Direction.WEST),
      through(Point.J, Direction.SOUTH)),
  SPRINT(
      "sprint",
      Point.P,
      through(Point.AS, Direction.EAST),
      through(Point.S, Direction.EAST),
      through(Point.CS, Direction.EAST),
      through(Point.Q, Direction.TURN),
      through(Point.CS, Direction.WEST),
      through(Point.S, Direction.WEST),
      through(Point.AS, Direction.WEST)),
  SLALOM(
      "slalom",
      Point.L,
      new Gate(Point.AN, Direction.EAST, 45),
      new Gate(Point.S, Direction.EAST, -45),
      new Gate(Point.CN, Direction.EAST, 45),
      through(Point.R, Direction.TURN),
      new Gate(Point.CS, Direction.WEST, -45),
      new Gate(Point.BN, Direction.WEST, 45),
      new Gate(Point.AS, Direction.WEST, -45));

  public static final String VERSION = "course-v1";
  public static final double LENGTH = 10;
  public static final double WIDTH = 5;
  public static final double CONE_RADIUS = .12;
  public static final List<Point> CONES = List.of(Point.A, Point.B, Point.C);
  public static final List<Tag> TAGS =
      List.of(
          new Tag(1, 0, 1.25, 0), new Tag(2, 0, 3.75, 0),
          new Tag(3, 10, 1.25, Math.PI), new Tag(4, 10, 3.75, Math.PI));

  public record Tag(int id, double x, double y, double yaw) {
    public static final double HEIGHT = .9;
    public static final double SIZE = .1651;
  }

  public enum Point {
    A(2.5, 2.5),
    B(5, 2.5),
    C(7.5, 2.5),
    AN(2.5, 3.75),
    AS(2.5, 1.25),
    BN(5, 3.75),
    S(5, 1.25),
    CN(7.5, 3.75),
    CS(7.5, 1.25),
    H(3.75, 2.5),
    J(6.25, 2.5),
    L(1.25, 2.5),
    R(8.75, 2.5),
    P(1.25, 1.25),
    Q(8.75, 1.25);

    public final double x;
    public final double y;

    Point(double x, double y) {
      this.x = x;
      this.y = y;
    }

    public double distance(double x, double y) {
      return Math.hypot(this.x - x, this.y - y);
    }
  }

  public enum Direction {
    NORTH,
    SOUTH,
    EAST,
    WEST,
    TURN
  }

  public record Gate(Point point, Direction direction, int headingDegrees) {
    public boolean verticalLine() {
      return direction == Direction.EAST || direction == Direction.WEST;
    }
  }

  private final String id;
  private final Point start;
  private final List<Gate> gates;

  Course(String id, Point start, Gate... gates) {
    this.id = id;
    this.start = start;
    this.gates = List.of(gates);
  }

  private static Gate through(Point point, Direction direction) {
    return new Gate(point, direction, 0);
  }

  public String id() {
    return id;
  }

  public Point start() {
    return start;
  }

  public List<Gate> gates() {
    return gates;
  }

  public static Course named(String name) {
    for (var course : values()) if (course.id.equals(name)) return course;
    throw new IllegalArgumentException("需要选择 course=double-eight、sprint 或 slalom，实际为 " + name);
  }
}
