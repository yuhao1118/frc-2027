// 车体的惯性、外廓和轮位参数。长度用米，质量用千克，惯量用 kg·m²。
// 四轮位置、转向和轮轴的物理输入由车型提供。实际载荷由接触求解。
package org.frcsim.swerve;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import org.frcsim.physics.BodySpec;
import org.frcsim.physics.BodySpec.Inertia;
import org.frcsim.physics.Vector3;

public record ChassisSpec(
    double massKg,
    double inertia,
    Part bumper,
    double wheelRadius,
    double wheelInertia,
    double friction,
    double bearingDragNm,
    double bumperFriction,
    double steerInertia,
    double steerDragNm,
    BrushTire tire,
    List<Wheel> wheels,
    Underbody underbody,
    List<Part> guards,
    BodySpec structure) {

  public static final double CHILD_MASS = .15;
  public static final double CHILD_INERTIA = .00015;

  /** 兼容只有底盘的车型，外廓同时作为完整保险杠。 */
  public ChassisSpec(
      double massKg,
      double inertia,
      Part bumper,
      double wheelRadius,
      double wheelInertia,
      double friction,
      double bearingDragNm,
      double bumperFriction,
      double steerInertia,
      double steerDragNm,
      BrushTire tire,
      List<Wheel> wheels,
      Underbody underbody) {
    this(
        massKg,
        inertia,
        bumper,
        wheelRadius,
        wheelInertia,
        friction,
        bearingDragNm,
        bumperFriction,
        steerInertia,
        steerDragNm,
        tire,
        wheels,
        underbody,
        List.of(bumper),
        null);
  }

  /** 保留轮组和车底接触，换用显式质量树及分段护垫。根体预算已扣除八个轴子体。 */
  public ChassisSpec assemble(Part envelope, List<Part> segments, BodySpec root) {
    var total = initialInertia(root);
    var base =
        new Underbody(
            total.center().z(),
            underbody.axleHeight(),
            total.xx(),
            total.yy(),
            underbody.friction(),
            underbody.parts());
    return new ChassisSpec(
        total.mass(),
        yawAtOrigin(total),
        envelope,
        wheelRadius,
        wheelInertia,
        friction,
        bearingDragNm,
        bumperFriction,
        steerInertia,
        steerDragNm,
        tire,
        wheels,
        base,
        segments,
        root);
  }

  private static double yawAtOrigin(Inertia total) {
    var p = total.center();
    return total.zz() + total.mass() * (p.x() * p.x() + p.y() * p.y());
  }

  public Inertia initialInertia(BodySpec root) {
    var result = root.assembled();
    for (var wheel : wheels) {
      var axle = new Vector3(wheel.x(), wheel.y(), underbody.axleHeight());
      result =
          result.plus(
              new Inertia(
                  2 * CHILD_MASS,
                  axle,
                  2 * CHILD_INERTIA,
                  2 * CHILD_INERTIA,
                  2 * CHILD_INERTIA,
                  0,
                  0,
                  0));
    }
    return result;
  }

  public List<BodySpec> movingBodies() {
    if (structure == null) {
      return List.of();
    }
    return structure.tree().skip(1).toList();
  }

  public List<String> partNames() {
    var result = new ArrayList<String>();
    for (var p : contactParts()) {
      result.add(p.name());
    }
    if (structure != null) {
      structure.tree().forEach(b -> b.shapes().forEach(box -> result.add(box.name())));
    }
    return List.copyOf(result);
  }

  /** 新轮平放时，硬件长方体的平面中心、外形、下沿净空与厚度。 */
  public record Part(
      String name,
      double x,
      double y,
      double length,
      double width,
      double bottom,
      double thickness) {
    public Part {
      if (name.isBlank()
          || !Double.isFinite(x)
          || !Double.isFinite(y)
          || !positive(length)
          || !positive(width)
          || !positive(bottom)
          || !positive(thickness)) {
        throw new IllegalArgumentException("车底硬件的名称、位置或尺寸无效");
      }
    }
  }

  /** 质心和轮轴高度均相对车体原点。只改变实际轮径即可模拟磨损。 */
  public record Underbody(
      double centerHeight,
      double axleHeight,
      double rollInertia,
      double pitchInertia,
      double friction,
      List<Part> parts) {
    public Underbody {
      parts = List.copyOf(parts);

      if (!positive(centerHeight)
          || !positive(axleHeight)
          || !positive(rollInertia)
          || !positive(pitchInertia)
          || !nonnegative(friction)
          || parts.stream().map(Part::name).distinct().count() != parts.size()) {
        throw new IllegalArgumentException("车体高度、惯量、滑动摩擦或部件名无效");
      }
    }

    /** 没有实测横滚和俯仰惯量时，用底面边长和两倍质心高的均匀长方体估计比例。 */
    public static Underbody estimate(
        double centerHeight,
        double axleHeight,
        double inertia,
        double length,
        double width,
        double friction,
        List<Part> parts) {
      double scale = inertia / (length * length + width * width);
      return new Underbody(
          centerHeight,
          axleHeight,
          scale * (width * width + 4 * centerHeight * centerHeight),
          scale * (length * length + 4 * centerHeight * centerHeight),
          friction,
          parts);
    }
  }

  public record Wheel(double x, double y, double gripScale) {
    public Wheel(double x, double y) {
      this(x, y, 1);
    }

    public Wheel {
      if (!Double.isFinite(x) || !Double.isFinite(y) || !nonnegative(gripScale)) {
        throw new IllegalArgumentException("轮位或抓地倍率无效");
      }
    }
  }

  /** 车底梁板与护垫均按安装顺序。摆车外廓不额外产生接触。 */
  public List<Part> contactParts() {
    var parts = new ArrayList<>(underbody.parts());
    parts.addAll(guards);
    return List.copyOf(parts);
  }

  public double grip(int axis) {
    return friction * wheels.get(axis).gripScale();
  }

  public ChassisSpec {
    wheels = List.copyOf(wheels);
    guards = List.copyOf(guards);
    var names = new HashSet<String>();
    for (var part : underbody.parts()) {
      names.add(part.name());
    }
    for (var part : guards) {
      if (!names.add(part.name()) || part.bottom() <= underbody.axleHeight() - wheelRadius) {
        throw new IllegalArgumentException("护垫重复或触地");
      }
    }
    if (structure != null) {
      validate(structure, names);
    }
    if (!positive(massKg)
        || !positive(inertia)
        || bumper.x() != 0
        || bumper.y() != 0
        || !positive(wheelRadius)
        || !positive(wheelInertia)
        || !nonnegative(friction)
        || !nonnegative(bearingDragNm)
        || !nonnegative(bumperFriction)
        || !positive(steerInertia)
        || !nonnegative(steerDragNm)
        || tire == null) {
      throw new IllegalArgumentException("车身、轮轴或接触参数无效");
    }

    double wear = underbody.axleHeight() - wheelRadius;

    if (underbody.centerHeight() <= wear
        || bumper.bottom() <= wear
        || underbody.parts().stream().anyMatch(p -> p.name().equals(bumper.name()))
        || underbody.parts().stream().anyMatch(p -> p.bottom() <= wear)) {
      throw new IllegalArgumentException("平放时质心和车底硬件须高于地面");
    }
    if (wheels.size() != 4
        || Math.abs(wheels.stream().mapToDouble(Wheel::x).sum()) > 1e-6
        || Math.abs(wheels.stream().mapToDouble(Wheel::y).sum()) > 1e-6) {
      throw new IllegalArgumentException("四轮几何中心须位于车体原点");
    }
  }

  private static void validate(BodySpec root, HashSet<String> parts) {
    if (root.joint() != null || !root.origin().equals(Vector3.ZERO)) {
      throw new IllegalArgumentException("根体必须固定在机器人原点");
    }
    var bodies = new HashMap<String, BodySpec>();
    var shapes = new HashMap<String, String>();
    for (var body : root.tree().toList()) {
      if (bodies.put(body.name(), body) != null) {
        throw new IllegalArgumentException("重复的刚体 " + body.name());
      }
      for (var box : body.shapes()) {
        if (!parts.add(box.name())) {
          throw new IllegalArgumentException("重复的接触体 " + box.name());
        }
        shapes.put(box.name(), body.name());
      }
    }
    var pairs = new HashSet<String>();
    for (var body : bodies.values()) {
      var j = body.joint();
      if (j != null && !j.driven()) {
        var source = bodies.get(j.follows());
        if (source == null
            || source.joint() == null
            || !source.joint().driven()
            || source.joint().kind() != j.kind()
            || source.joint().initial() != j.initial()
            || source.joint().upper() != j.upper()
            || source.joint().lower() != j.lower()) {
          throw new IllegalArgumentException("从动轴缺少匹配的主动轴 " + body.name());
        }
      }
      for (var box : body.shapes()) {
        for (String other : box.contacts()) {
          if (!shapes.containsKey(other)
              || body.name().equals(shapes.get(other))
              || pairs.contains(other + "/" + box.name())
              || !pairs.add(box.name() + "/" + other)) {
            throw new IllegalArgumentException("无效的同车接触对 " + box.name() + "/" + other);
          }
        }
      }
    }
  }

  private static boolean positive(double value) {
    return Double.isFinite(value) && value > 0;
  }

  private static boolean nonnegative(double value) {
    return Double.isFinite(value) && value >= 0;
  }
}
