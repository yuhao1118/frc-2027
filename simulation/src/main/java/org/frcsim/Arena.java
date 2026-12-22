// 平面保险杠碰撞与车轮、车底支撑共用同一车体。所有车在同一时刻抵达接触点。
// dyn4j 只在库内使用。每个子步合并同一对物体的所有接触点并保留法向冲量。
package org.frcsim;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.function.DoubleBinaryOperator;
import org.dyn4j.collision.narrowphase.Gjk;
import org.dyn4j.dynamics.Body;
import org.dyn4j.dynamics.contact.SolvedContact;
import org.dyn4j.geometry.Convex;
import org.dyn4j.geometry.Geometry;
import org.dyn4j.geometry.MassType;
import org.dyn4j.geometry.Vector2;
import org.dyn4j.world.ContactCollisionData;
import org.dyn4j.world.World;
import org.dyn4j.world.listener.ContactListenerAdapter;

public final class Arena {
  public record Point(double x, double y) {
    public Point {
      if (!Double.isFinite(x) || !Double.isFinite(y)) throw new IllegalArgumentException("坐标无效");
    }
  }

  public record Pose(double x, double y, double yaw) {
    public Pose {
      if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(yaw)) {
        throw new IllegalArgumentException("位姿无效");
      }
    }
  }

  public record Velocity(double vx, double vy, double omega) {
    public Velocity {
      if (!Double.isFinite(vx) || !Double.isFinite(vy) || !Double.isFinite(omega)) {
        throw new IllegalArgumentException("速度无效");
      }
    }
  }

  public enum Phase {
    BEGIN,
    HOLD,
    END
  }

  public record Contact(
      double time, String first, String second, Phase phase, Point point, double normalImpulse) {
    public boolean involves(String id) {
      return first.equals(id) || second.equals(id);
    }
  }

  private record Pair(String first, String second) {}

  private record Impact(Point point, double impulse) {}

  private final World<Body> world = new World<>();
  private final Set<String> names = new HashSet<>();
  private final List<SwerveChassis> cars = new ArrayList<>();
  private final List<Ramp> ramps = new ArrayList<>();
  private final List<Body> rampFootprints = new ArrayList<>();
  private final double stepSeconds;
  private final DoubleBinaryOperator gripScale;
  private long steps;
  private Map<Pair, Impact> current = new LinkedHashMap<>();

  public Arena(double stepSeconds) {
    this(stepSeconds, (x, y) -> 1);
  }

  /** 在每轮场地接触点取地面摩擦倍率。 */
  public Arena(double stepSeconds, DoubleBinaryOperator gripScale) {
    if (!(stepSeconds > 0 && stepSeconds <= .02))
      throw new IllegalArgumentException("物理步长须在 (0,20 ms] 内");
    this.stepSeconds = stepSeconds;
    this.gripScale = Objects.requireNonNull(gripScale);
    world.setGravity(0, 0);
    world.addContactListener(
        new ContactListenerAdapter<>() {
          @Override
          public void postSolve(ContactCollisionData<Body> collision, SolvedContact contact) {
            if (!contact.isSolved()) return;
            var constraint = collision.getContactConstraint();
            var first = (String) constraint.getBody1().getUserData();
            var second = (String) constraint.getBody2().getUserData();
            if (first.compareTo(second) > 0) {
              var swap = first;
              first = second;
              second = swap;
            }
            var point = contact.getPoint();
            var impact = new Impact(new Point(point.x, point.y), contact.getNormalImpulse());
            current.merge(new Pair(first, second), impact, Arena::combine);
          }
        });
  }

  private static Impact combine(Impact left, Impact right) {
    return new Impact(
        new Point((left.point.x + right.point.x) / 2, (left.point.y + right.point.y) / 2),
        left.impulse + right.impulse);
  }

  /** 坡在车前登记。矩形投影只拦截非法开局，不会在行车时产生碰墙冲量。 */
  public void ramp(String name, Ramp ramp) {
    if (!cars.isEmpty()) throw new IllegalStateException("请在摆车前登记坡面");
    var footprint = footprint(ramp.pose(), ramp.length(), ramp.width());
    checkName(name);
    checkOverlap(name, footprint);
    names.add(name);
    footprint.setUserData(name);
    rampFootprints.add(footprint);
    ramps.add(ramp);
  }

  public void box(String name, Pose center, double length, double width) {
    obstacle(name, center, Geometry.createRectangle(length, width));
  }

  public void disk(String name, Point center, double radius) {
    obstacle(name, new Pose(center.x, center.y, 0), Geometry.createCircle(radius));
  }

  /** 按逆时针顺序提供凸多边形的场地坐标。 */
  public void polygon(String name, List<Point> vertices) {
    var points = vertices.stream().map(p -> new Vector2(p.x, p.y)).toArray(Vector2[]::new);
    obstacle(name, new Pose(0, 0, 0), Geometry.createPolygon(points));
  }

  private void obstacle(String name, Pose center, Convex shape) {
    var body = new Body();
    body.addFixture(shape, 1, .45, 0);
    body.setMass(MassType.INFINITE);
    body.rotate(center.yaw);
    body.translate(center.x, center.y);
    add(name, body);
  }

  public SwerveChassis car(String name, ChassisSpec spec, Pose pose) {
    return car(name, spec, pose, new Velocity(0, 0, 0));
  }

  /** 开局速度采用场地坐标，常规摆车用零速重载。 */
  public SwerveChassis car(String name, ChassisSpec spec, Pose pose, Velocity initial) {
    var body = new Body();
    var car = new SwerveChassis(body, spec, pose, initial);
    add(name, body);
    cars.add(car);
    return car;
  }

  private void checkName(String name) {
    if (steps != 0) throw new IllegalStateException("运行中不能重新摆场");
    if (name.isBlank() || names.contains(name)) throw new IllegalArgumentException("场内物体名称重复或缺失");
  }

  private void add(String name, Body body) {
    checkName(name);
    checkOverlap(name, body);
    names.add(name);
    body.setUserData(name);
    world.addBody(body);
  }

  /** 在构造运动设备前，检查本车与场内实体、其他同尺寸预摆车辆是否重叠。 */
  public void checkFootprint(
      String name, Pose pose, double length, double width, Pose... otherStarts) {
    var body = footprint(pose, length, width);
    checkOverlap(name, body);
    for (var start : otherStarts) {
      var other = footprint(start, length, width);
      if (overlaps(body, other))
        throw new IllegalArgumentException("开局车辆重叠 " + name + " / " + start);
    }
  }

  private static Body footprint(Pose pose, double length, double width) {
    var body = new Body();
    body.addFixture(Geometry.createRectangle(length, width));
    body.setMass(MassType.NORMAL);
    body.rotate(pose.yaw);
    body.translate(pose.x, pose.y);
    return body;
  }

  private static boolean overlaps(Body body, Body other) {
    return new Gjk()
        .detect(
            body.getFixture(0).getShape(),
            body.getTransform(),
            other.getFixture(0).getShape(),
            other.getTransform());
  }

  private void checkOverlap(String name, Body body) {
    for (var ramp : rampFootprints) {
      if (overlaps(body, ramp)) {
        throw new IllegalArgumentException(
            "开局与坡重叠 " + name + " / " + ramp.getUserData() + "，请放在整车能平放的空地");
      }
    }
    for (var other : world.getBodies()) {
      if (body.isStatic() && other.isStatic()) continue;
      if (overlaps(body, other)) {
        throw new IllegalArgumentException("开局重叠 " + name + " / " + other.getUserData());
      }
    }
  }

  public double time() {
    return steps * stepSeconds;
  }

  public List<Contact> step() {
    for (var car : cars) car.begin(stepSeconds, steps + 1);
    var previous = current;
    current = new LinkedHashMap<>();
    // 所有车一起走到最早的预计接触时刻，剩余时间在本步内用完。
    double remaining = stepSeconds;
    int segments = 0;
    while (remaining > 1e-12) {
      double dt = remaining;
      for (var car : cars) dt = Math.min(dt, car.sweep(ramps, remaining));
      if (++segments >= 8 && dt < remaining) {
        for (var car : cars) car.exhaustBudget();
        dt = remaining;
      }
      for (var car : cars) car.applyTraction(dt, gripScale);
      world.step(1, dt);
      for (var car : cars) car.finish(dt);
      remaining -= dt;
    }
    steps++;
    for (var car : cars) car.end(ramps);
    if (previous.isEmpty() && current.isEmpty()) return List.of();
    List<Contact> events = new ArrayList<>();
    current.forEach(
        (pair, impact) -> {
          Phase phase = Phase.BEGIN;
          if (previous.containsKey(pair)) phase = Phase.HOLD;
          events.add(
              new Contact(time(), pair.first, pair.second, phase, impact.point, impact.impulse));
        });
    previous.forEach(
        (pair, impact) -> {
          if (!current.containsKey(pair))
            events.add(new Contact(time(), pair.first, pair.second, Phase.END, impact.point, 0));
        });
    return List.copyOf(events);
  }
}
