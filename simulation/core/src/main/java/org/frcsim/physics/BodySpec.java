// 一个相对父体安装的运动总成。质量属性相对自身质心，接触体相对本体零位。
// 固定部件先合并惯量，再用独立接触体保留各部件的接触身份。
package org.frcsim.physics;

import java.util.List;
import java.util.stream.Stream;
import org.frcsim.physics.JointSpec.Axis;
import org.frcsim.physics.JointSpec.Kind;

public record BodySpec(
    String name,
    Vector3 origin,
    JointSpec joint,
    Inertia inertia,
    List<Shape> shapes,
    List<BodySpec> children) {

  /** 对称惯量张量，单位 kg·m²。非对角项已包含负号。 */
  public record Inertia(
      double mass,
      Vector3 center,
      double xx,
      double yy,
      double zz,
      double xy,
      double xz,
      double yz) {
    public Inertia {
      // 实体要求任一主惯量严格小于其余两个之和，即 tr(I)/2 - I 正定。
      double h = (xx + yy + zz) / 2;
      if (!Double.isFinite(mass + h + xy + xz + yz)
          || mass <= 0
          || center == null
          || !positive(xx, yy, zz, xy, xz, yz)
          || !positive(h - xx, h - yy, h - zz, -xy, -xz, -yz)) {
        throw new IllegalArgumentException("质量或主惯量无效");
      }
    }

    private static boolean positive(double x, double y, double z, double a, double b, double c) {
      return x > 0
          && x * y > a * a
          && x * y * z + 2 * a * b * c > x * c * c + y * b * b + z * a * a;
    }

    public static Inertia box(
        double kg, Vector3 center, double length, double width, double height) {
      if (!(length > 0 && width > 0 && height > 0)) {
        throw new IllegalArgumentException("惯量盒尺寸无效");
      }
      double x = length * length * kg / 12,
          y = width * width * kg / 12,
          z = height * height * kg / 12;
      return new Inertia(kg, center, y + z, x + z, x + y, 0, 0, 0);
    }

    /** 平行轴定理，合并后仍以整体质心为参考。 */
    public Inertia plus(Inertia b) {
      double total = mass + b.mass;
      Vector3 delta = b.center.plus(center.opposite());
      double x = delta.x(), y = delta.y(), z = delta.z(), k = mass * b.mass / total;
      return new Inertia(
          total,
          center.plus(delta.times(b.mass / total)),
          xx + b.xx + k * (y * y + z * z),
          yy + b.yy + k * (x * x + z * z),
          zz + b.zz + k * (x * x + y * y),
          xy + b.xy - k * x * y,
          xz + b.xz - k * x * z,
          yz + b.yz - k * y * z);
    }

    private Vector3 multiply(Vector3 v) {
      return new Vector3(
          xx * v.x() + xy * v.y() + xz * v.z(),
          xy * v.x() + yy * v.y() + yz * v.z(),
          xz * v.x() + yz * v.y() + zz * v.z());
    }

    private Inertia inParent(Vector3 origin, JointSpec joint) {
      double angle = 0;
      var axis = joint.axis();
      if (joint.kind() == Kind.SLIDE) {
        origin = origin.plus(axis.unit.times(joint.initial()));
      } else {
        angle = joint.initial();
      }
      Vector3 x = axis.rotate(Axis.X.unit, -angle),
          y = axis.rotate(Axis.Y.unit, -angle),
          z = axis.rotate(Axis.Z.unit, -angle);
      return new Inertia(
          mass,
          origin.plus(axis.rotate(center, angle)),
          x.dot(multiply(x)),
          y.dot(multiply(y)),
          z.dot(multiply(z)),
          x.dot(multiply(y)),
          x.dot(multiply(z)),
          y.dot(multiply(z)));
    }
  }

  /** 普通盒或局部 Y 向圆柱。圆辊的扫掠不能用方角代替，显式列出需检查的同车部件。 */
  public record Shape(
      String name, Vector3 center, Vector3 size, List<String> contacts, boolean roller) {
    public Shape(String name, Vector3 center, Vector3 size, List<String> contacts) {
      this(name, center, size, contacts, false);
    }

    public static Shape roller(
        String name, Vector3 center, double diameter, double length, List<String> contacts) {
      return new Shape(name, center, new Vector3(diameter, length, diameter), contacts, true);
    }

    public Shape {
      contacts = List.copyOf(contacts);
      if (!name.matches("[a-z][a-z0-9_]*")
          || center == null
          || size.x() <= 0
          || size.y() <= 0
          || size.z() <= 0
          || roller && size.x() != size.z()) {
        throw new IllegalArgumentException("接触体名称或尺寸无效");
      }
    }
  }

  public BodySpec {
    shapes = List.copyOf(shapes);
    children = List.copyOf(children);
    if (!name.matches("[a-z][a-z0-9_]*")
        || name.matches("[ws][0-3]")
        || origin == null
        || inertia == null
        || children.stream().anyMatch(b -> b.joint == null)) {
      throw new IllegalArgumentException("本体名称、惯性或子轴缺失");
    }
  }

  public static BodySpec base(Inertia inertia, List<Shape> shapes, List<BodySpec> children) {
    return new BodySpec("base", Vector3.ZERO, null, inertia, shapes, children);
  }

  public Stream<BodySpec> tree() {
    return Stream.concat(Stream.of(this), children.stream().flatMap(BodySpec::tree));
  }

  public Inertia assembled() {
    Inertia total = inertia;
    for (var child : children) {
      total = total.plus(child.assembled().inParent(child.origin, child.joint));
    }
    return total;
  }
}
