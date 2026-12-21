// practice-v2 的标线与过门顺序，只依赖 Java。以蓝方左下角为原点，单位为米。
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

  public static final String VERSION = "practice-v2";
  public static final double LENGTH = 16;
  public static final double WIDTH = 16;

  // 北区胶带只用于判罚，整车可以自由跨过它到南区。
  public static final double WEST = 3;
  public static final double EAST = 13;
  public static final double SOUTH = 9.5;
  public static final double NORTH = 14.5;
  public static final double CONE_RADIUS = .12;
  public static final List<Point> CONES = List.of(Point.A, Point.B, Point.C);
  public static final List<Tag> TAGS =
      List.of(
          new Tag(1, 3, 10.75, 0.9, 0),
          new Tag(2, 3, 13.25, 0.9, 0),
          new Tag(3, 13, 10.75, 0.9, Math.PI),
          new Tag(4, 13, 13.25, 0.9, Math.PI),
          new Tag(5, 0, 1.5, 1.3, 0),
          new Tag(6, 0, 4, 1.3, 0),
          new Tag(7, 0, 6.5, 1.3, 0),
          new Tag(8, 16, 1.5, 1.3, Math.PI),
          new Tag(9, 16, 4, 1.3, Math.PI),
          new Tag(10, 16, 6.5, 1.3, Math.PI),
          new Tag(11, 7.1, 2.1, 1.3, Math.PI),
          new Tag(12, 7.1, 3.1, 1.3, Math.PI),
          new Tag(13, 8.9, 5.9, 1.3, 0),
          new Tag(14, 8.9, 4.9, 1.3, 0));

  public record Tag(int id, double x, double y, double z, double yaw) {
    public static final double SIZE = .1651;
  }

  public enum Point {
    A(5.5, 12),
    B(8, 12),
    C(10.5, 12),
    AN(5.5, 13.25),
    AS(5.5, 10.75),
    BN(8, 13.25),
    S(8, 10.75),
    CN(10.5, 13.25),
    CS(10.5, 10.75),
    H(6.75, 12),
    J(9.25, 12),
    L(4.25, 12),
    R(11.75, 12),
    P(4.25, 10.75),
    Q(11.75, 10.75);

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
