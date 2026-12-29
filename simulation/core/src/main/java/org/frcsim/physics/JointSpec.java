// 一根轴的零位、限位和初始读数均在父体坐标中定义，转动用 rad，滑动用 m。
// 线性从动轴由求解器约束，不分配电机，也不复制主动轴反馈。
package org.frcsim.physics;

public record JointSpec(
    Kind kind,
    Axis axis,
    double lower,
    double upper,
    double initial,
    double armature,
    double damping,
    String follows) {
  public enum Kind {
    HINGE,
    SLIDE
  }

  public enum Axis {
    X(new Vector3(1, 0, 0)),
    NEGATIVE_X(new Vector3(-1, 0, 0)),
    Y(new Vector3(0, 1, 0)),
    Z(new Vector3(0, 0, 1));

    final Vector3 unit;

    Axis(Vector3 unit) {
      this.unit = unit;
    }

    Vector3 rotate(Vector3 v, double angle) {
      double c = Math.cos(angle), s = Math.sin(angle);
      return switch (this) {
        case NEGATIVE_X -> X.rotate(v, -angle);
        case X -> new Vector3(v.x(), c * v.y() - s * v.z(), s * v.y() + c * v.z());
        case Y -> new Vector3(c * v.x() + s * v.z(), v.y(), c * v.z() - s * v.x());
        case Z -> new Vector3(c * v.x() - s * v.y(), s * v.x() + c * v.y(), v.z());
      };
    }
  }

  public JointSpec {
    if (kind == null
        || axis == null
        || follows == null
        || !Double.isFinite(lower + upper + initial + armature + damping)
        || lower >= upper
        || initial < lower
        || initial > upper
        || armature < 0
        || damping < 0) {
      throw new IllegalArgumentException("关节轴、限位、初始值或损耗无效");
    }
    if (!follows.isEmpty() && kind != Kind.SLIDE) {
      throw new IllegalArgumentException("仅支持滑轨等行程联动");
    }
  }

  public boolean driven() {
    return follows.isEmpty();
  }
}
