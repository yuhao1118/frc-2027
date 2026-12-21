// 平面车体的惯性、外廓和轮位参数。长度用米，质量用千克，惯量用 kg·m²。
// 各轮的轮载比例和轮轴惯量独立于车身，输入顺序由宿主和传感器约定。
package org.frcsim;

import java.util.List;

public record ChassisSpec(
    double massKg,
    double inertia,
    double length,
    double width,
    double wheelRadius,
    double wheelInertia,
    double friction,
    double bearingDragNm,
    double bumperFriction,
    double restitution,
    List<Wheel> wheels) {
  public record Wheel(double x, double y, double loadFraction) {
    public Wheel {
      if (!Double.isFinite(x) || !Double.isFinite(y) || !(loadFraction >= 0 && loadFraction <= 1)) {
        throw new IllegalArgumentException("轮位或静态轮载无效");
      }
    }
  }

  public ChassisSpec {
    wheels = List.copyOf(wheels);
    if (!positive(massKg)
        || !positive(inertia)
        || !positive(length)
        || !positive(width)
        || !positive(wheelRadius)
        || !positive(wheelInertia)
        || !nonnegative(friction)
        || !nonnegative(bearingDragNm)
        || !nonnegative(bumperFriction)
        || !(restitution >= 0 && restitution <= 1)) {
      throw new IllegalArgumentException("车身、轮轴或接触参数无效");
    }
    double sum = wheels.stream().mapToDouble(Wheel::loadFraction).sum();
    if (wheels.size() != 4 || Math.abs(sum - 1) > 1e-9) {
      throw new IllegalArgumentException("四轮静态轮载比例之和必须为 1");
    }
  }

  private static boolean positive(double value) {
    return Double.isFinite(value) && value > 0;
  }

  private static boolean nonnegative(double value) {
    return Double.isFinite(value) && value >= 0;
  }
}
