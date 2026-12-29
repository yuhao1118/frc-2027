// 组织同一张场地的所有刚体。摆好车后编译一次模型，所有车每子步一起前进。
// 固定步长、单线程持有，通过 close 释放本机资源。接触事件只用于观测。
package org.frcsim.physics;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.frcsim.swerve.ChassisSpec;

public final class MujocoWorld implements AutoCloseable {
  public record Point(double x, double y) {
    public Point plus(Point other) {
      return new Point(x + other.x, y + other.y);
    }

    public Point minus(Point other) {
      return new Point(x - other.x, y - other.y);
    }

    public Point times(double scale) {
      return new Point(x * scale, y * scale);
    }

    public double norm() {
      return Math.hypot(x, y);
    }

    public Point {
      if (!Double.isFinite(x) || !Double.isFinite(y)) {
        throw new IllegalArgumentException("坐标无效");
      }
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

  private record Fixed(String id, String name, Ramp ramp) {}

  private final double dt;
  private final List<SwerveChassis> cars = new ArrayList<>();
  private final List<Fixed> fixed = new ArrayList<>();
  private final Map<String, Footprint> starts = new LinkedHashMap<>();
  private final Mjcf layout = new Mjcf();
  private Map<Pair, Impact> previous = Map.of();
  private String[] owners;
  private String[] labels;
  private boolean[] surfaces;
  private Ramp[] ramps;
  private Mujoco world;
  private boolean closed;
  private double time;

  public MujocoWorld(double stepSeconds) {
    if (!(stepSeconds > 0 && stepSeconds <= .001)) {
      throw new IllegalArgumentException("物理步长应在 0 至 1 ms 之间");
    }

    dt = stepSeconds;
  }

  private void name(String name) {
    if (closed || world != null) {
      throw new IllegalStateException("不能重新摆场");
    }
    if (name.isBlank() || starts.containsKey(name)) {
      throw new IllegalArgumentException("物体名称空白或重复 " + name);
    }
  }

  private String fixed(String name, Footprint shape, Ramp ramp) {
    name(name);

    if (!cars.isEmpty()) {
      throw new IllegalStateException("先摆场再放车");
    }

    if (ramp != null) {
      check(name, shape);
    }

    starts.put(name, shape);
    String id = "g" + fixed.size();
    fixed.add(new Fixed(id, name, ramp));

    return id;
  }

  public void ramp(String name, Ramp ramp) {
    var footprint = Footprint.box(ramp.pose(), ramp.length(), ramp.width());
    layout.ramp(fixed(name, footprint, ramp), ramp);
  }

  public void box(String name, Pose pose, double length, double width) {
    box(name, pose, length, width, 0, 1);
  }

  public void box(
      String name, Pose pose, double length, double width, double bottom, double height) {
    if (!(length > 0 && width > 0 && bottom >= 0 && height > 0)
        || !Double.isFinite(length + width + bottom + height)) {
      throw new IllegalArgumentException("障碍尺寸无效 " + name);
    }

    String id = fixed(name, Footprint.box(pose, length, width), null);
    layout.box(id, pose, length, width, bottom, height);
  }

  public void disk(String name, Point center, double radius) {
    if (!(radius > 0 && Double.isFinite(radius))) {
      throw new IllegalArgumentException("圆柱半径无效");
    }

    layout.disk(fixed(name, new Footprint(List.of(center), radius), null), center, radius, 1);
  }

  public void polygon(String name, List<Point> vertices) {
    var points = List.copyOf(vertices);

    if (points.size() < 3) {
      throw new IllegalArgumentException("多边形顶点不足");
    }

    for (int i = 0; i < points.size(); i++) {
      var a = points.get(i);
      var b = points.get((i + 1) % points.size());

      for (var p : points) {
        if (p == a || p == b) {
          continue;
        }

        if ((b.x - a.x) * (p.y - a.y) <= (b.y - a.y) * (p.x - a.x)) {
          throw new IllegalArgumentException("需要逆时针凸多边形 " + name);
        }
      }
    }

    layout.polygon(fixed(name, new Footprint(points, 0), null), points, 1);
  }

  public void checkFootprint(
      String name, Pose pose, double length, double width, Pose... otherStarts) {
    var shape = Footprint.box(pose, length, width);
    check(name, shape);

    for (var other : otherStarts) {
      if (shape.overlaps(Footprint.box(other, length, width))) {
        throw new IllegalArgumentException("开局车辆重叠 " + name + " / " + other);
      }
    }
  }

  private void check(String name, Footprint shape) {
    for (var entry : starts.entrySet()) {
      if (shape.overlaps(entry.getValue())) {
        throw new IllegalArgumentException("开局重叠 " + name + " / " + entry.getKey());
      }
    }
  }

  public SwerveChassis car(String name, ChassisSpec spec, Pose pose) {
    return car(name, spec, pose, new Velocity(0, 0, 0));
  }

  public SwerveChassis car(String name, ChassisSpec spec, Pose pose, Velocity initial) {
    name(name);

    if (cars.size() >= 30) {
      throw new IllegalArgumentException("碰撞掩码已用尽");
    }

    var shape = Footprint.box(pose, spec.bumper().length(), spec.bumper().width());
    check(name, shape);
    layout.car(cars.size(), spec, pose, 0, 0, 0);
    starts.put(name, shape);
    var car = new SwerveChassis(this, cars.size(), name, spec, pose, initial);
    cars.add(car);

    return car;
  }

  public static String version() {
    return Mujoco.version();
  }

  public double time() {
    return time;
  }

  void requireOpen() {
    if (closed) {
      throw new IllegalStateException("场地已关闭");
    }
  }

  public void start() {
    if (closed) {
      throw new IllegalStateException("场地已关闭");
    }

    if (world != null) {
      return;
    }

    if (cars.isEmpty()) {
      throw new IllegalStateException("需要先放车");
    }

    world = new Mujoco(layout.xml(dt));

    try {
      var initial = new double[3 * cars.size()];
      int k = 0;

      for (var car : cars) {
        initial[k++] = car.initial.vx;
        initial[k++] = car.initial.vy;
        initial[k++] = car.initial.omega;
      }
      var bindings = new ArrayList<Mujoco.Binding>();
      for (var car : cars) {
        car.register(bindings);
      }
      world.bind(initial, bindings);
      labels = new String[world.geomCount()];
      owners = new String[world.geomCount()];
      surfaces = new boolean[owners.length];
      ramps = new Ramp[owners.length];
      int floor = world.geometry("floor");
      owners[floor] = "floor";
      surfaces[floor] = true;

      for (var f : fixed) {
        int g = world.geometry(f.id);
        owners[g] = f.name;
        ramps[g] = f.ramp;
        surfaces[g] = f.ramp != null;
      }
      for (var car : cars) {
        car.bind(world, owners, labels);
      }
    } catch (RuntimeException | Error failure) {
      close();
      throw failure;
    }
  }

  /** 原生求解和状态交换的累计墙钟时间。只作性能诊断，不参与积分。 */
  public long nativeNanos() {
    if (world == null) {
      return 0;
    }

    return world.nativeNanos;
  }

  public List<Contact> step() {
    start();

    for (var car : cars) {
      car.prepare(world);
    }

    // 先在同一姿态下试算支撑和轮胎力，只有 step 推进时间。接触取自本步，车身状态取自步末。
    int count = world.prepare();
    MujocoTireContacts.apply(world, cars, count, dt);
    time = world.step();
    var contacts = collect(count);
    world.sample();

    for (var car : cars) {
      car.publish(world, dt, time);
    }

    return contacts;
  }

  private List<Contact> collect(int count) {
    Map<Pair, Impact> hits = new LinkedHashMap<>();
    var data = world.contacts;

    for (int i = 0; i < count; i++) {
      int k = i * Mujoco.CONTACT;
      int a = (int) data.get(k);
      int b = (int) data.get(k + 1);
      double force = data.get(k + 9);
      var p = Vector3.at(data, k + 2);

      if (surfaces[a] || surfaces[b]) {
        int s = a, g = b;
        var n = Vector3.at(data, k + 5);

        if (surfaces[b]) {
          s = b;
          g = a;
          n = n.opposite();
        }

        int faces = Ramp.FLOOR;

        if (ramps[s] != null) {
          faces = ramps[s].faces(p);
        }

        int axis = (int) world.tires.get(i * Mujoco.TIRE);

        if (axis >= 0) {
          cars.get(axis / 4).wheel(world, i, axis % 4, force, faces, dt);
        } else {
          for (var car : cars) {
            if (car.support(g, p, n, faces, force * dt, data.get(k + 10) * dt)) {
              break;
            }
          }
        }

        continue;
      }

      if (force <= 0) {
        continue;
      }

      // 同一对物体可能有多个接触点。按名称排序以便跨步识别同一对，再合并本步的冲量。
      String first = owners[a], second = owners[b];
      for (var car : cars) {
        if (car.spec.structure() == null) {
          continue;
        }
        if (first.equals(car.name)) {
          String other = second;
          if (first.equals(second)) {
            other = labels[b];
          }
          car.contact(labels[a], other, p, force * dt);
        } else if (second.equals(car.name)) {
          car.contact(labels[b], first, p, force * dt);
        }
      }
      if (first.equals(second)) {
        continue;
      }
      if (first.compareTo(second) > 0) {
        first = owners[b];
        second = owners[a];
      }

      var pair = new Pair(first, second);
      var old = hits.get(pair);
      double impulse = force * dt;

      if (old != null) {
        impulse += old.impulse;
      }

      hits.put(pair, new Impact(new Point(p.x(), p.y()), impulse));
    }

    if (hits.isEmpty() && previous.isEmpty()) {
      return List.of();
    }

    List<Contact> events = new ArrayList<>();
    hits.forEach(
        (pair, hit) -> {
          Phase phase = Phase.BEGIN;

          if (previous.containsKey(pair)) {
            phase = Phase.HOLD;
          }

          events.add(new Contact(time, pair.first, pair.second, phase, hit.point, hit.impulse));
        });
    previous.forEach(
        (pair, hit) -> {
          if (!hits.containsKey(pair)) {
            events.add(new Contact(time, pair.first, pair.second, Phase.END, hit.point, 0));
          }
        });
    previous = hits;

    return List.copyOf(events);
  }

  @Override
  public void close() {
    closed = true;

    if (world != null) {
      world.close();
    }
  }
}
