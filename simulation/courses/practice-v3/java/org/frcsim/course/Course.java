// practice-v3 的标线与过门顺序，只依赖 Java。以蓝方左下角为原点，单位为米。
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
      through(Point.FIRST, Direction.EAST),
      through(Point.MID, Direction.EAST),
      through(Point.LAST, Direction.EAST),
      through(Point.Q, Direction.TURN),
      through(Point.LAST, Direction.WEST),
      through(Point.MID, Direction.WEST),
      through(Point.FIRST, Direction.WEST)),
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

  public static final String VERSION = "practice-v3";
  public static final double LENGTH = 16.518;
  public static final double WIDTH = 8.043;

  // 胶带只用于计分。自由驾驶可以从绕桩区沿直道开到另一半场。
  public record Bounds(double west, double south, double east, double north) {}

  public static final Bounds CONE_ZONE = new Bounds(.25, 3, 7.75, 7);
  public static final Bounds STRAIGHT = new Bounds(.25, .10, 16.25, 1.90);
  public static final double CONE_RADIUS = .12;
  public static final List<Point> CONES = List.of(Point.A, Point.B, Point.C);
  public static final List<Tag> TAGS =
      List.of(
          new Tag(1, 0, 4, .9, 0),
          new Tag(2, 0, 6, .9, 0),
          new Tag(3, 7.9, 3.35, .9, Math.PI),
          new Tag(4, 7.9, 4.65, .9, Math.PI),
          new Tag(5, 0, 1.25, 1.3, 0),
          new Tag(6, 0, 2.75, 1.3, 0),
          new Tag(7, LENGTH, 1.25, 1.3, Math.PI),
          new Tag(8, LENGTH, 3, 1.3, Math.PI),
          new Tag(9, LENGTH, 5, 1.3, Math.PI),
          new Tag(10, LENGTH, 6.8, 1.3, Math.PI),
          new Tag(11, 8.6, 3.35, 1.3, 0),
          new Tag(12, 8.6, 4.65, 1.3, 0),
          new Tag(13, 2, WIDTH, 1.3, -Math.PI / 2),
          new Tag(14, 6, WIDTH, 1.3, -Math.PI / 2));

  public record Tag(int id, double x, double y, double z, double yaw) {
    public static final double SIZE = .1651;
  }

  public enum Point {
    A(2, 5),
    B(4, 5),
    C(6, 5),
    AN(2, 6),
    AS(2, 4),
    BN(4, 6),
    S(4, 4),
    CN(6, 6),
    CS(6, 4),
    H(3, 5),
    J(5, 5),
    L(1, 5),
    R(7, 5),
    P(2, 1),
    FIRST(4, 1),
    MID(8.25, 1),
    LAST(12.5, 1),
    Q(14.5, 1);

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

  public Bounds bounds() {
    if (this == SPRINT) return STRAIGHT;
    return CONE_ZONE;
  }

  // 穿桩从 A 南沿末弯向北回 L。其余两项向西回家。
  public Direction finishDirection() {
    if (this == SLALOM) return Direction.NORTH;
    return Direction.WEST;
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
