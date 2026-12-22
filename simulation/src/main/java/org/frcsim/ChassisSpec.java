// 车体的惯性、外廓和轮位参数。长度用米，质量用千克，惯量用 kg·m²。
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
    List<Wheel> wheels,
    Underbody underbody) {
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

    /** 没有实测横滚和俯仰惯量时，用矩形薄板的比例分摊偏航惯量。 */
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
          scale * width * width,
          scale * length * length,
          friction,
          parts);
    }
  }

  public ChassisSpec(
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
    this(
        massKg,
        inertia,
        length,
        width,
        wheelRadius,
        wheelInertia,
        friction,
        bearingDragNm,
        bumperFriction,
        restitution,
        wheels,
        Underbody.estimate(.20, wheelRadius, inertia, length, width, .20, List.of()));
  }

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
    double wear = underbody.axleHeight() - wheelRadius;
    if (underbody.centerHeight() <= wear
        || underbody.parts().stream().anyMatch(p -> p.bottom() <= wear)) {
      throw new IllegalArgumentException("平放时质心和车底硬件须高于地面");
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
