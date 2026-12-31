// 车体的惯性、外廓和轮位参数。长度用米，质量用千克，惯量用 kg·m²。
// 四轮位置、转向和轮轴的物理输入由车型提供。实际载荷由接触求解。
package org.frcsim.swerve;

import java.util.ArrayList;
import java.util.List;

public record ChassisSpec(
    double massKg,
    double inertia,
    Part bumper,
    double bumperFriction,
    Underbody underbody,
    WheelDynamics wheelDynamics,
    Steering steering,
    List<Wheel> wheels) {
  /** 四轮共用的实际半径、轴端惯量和轴承阻力。轮胎抓地还要乘各轮的 gripScale。 */
  public record WheelDynamics(
      double radius, double inertia, double bearingDragNm, BrushTire tire, double friction) {}

  /** 舵轴的等效惯量与摩擦转矩。 */
  public record Steering(double inertia, double dragNm) {}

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

  /** 车底梁板沿用输入顺序，末项是也可能触地或碰到坡侧的保险杠。 */
  public List<Part> contactParts() {
    var parts = new ArrayList<>(underbody.parts());
    parts.add(bumper);
    return List.copyOf(parts);
  }

  public double grip(int axis) {
    return wheelDynamics.friction() * wheels.get(axis).gripScale();
  }

  public ChassisSpec {
    wheels = List.copyOf(wheels);

    if (!positive(massKg)
        || !positive(inertia)
        || bumper.x() != 0
        || bumper.y() != 0
        || !positive(wheelDynamics.radius())
        || !positive(wheelDynamics.inertia())
        || !nonnegative(wheelDynamics.friction())
        || !nonnegative(wheelDynamics.bearingDragNm())
        || !nonnegative(bumperFriction)
        || !positive(steering.inertia())
        || !nonnegative(steering.dragNm())
        || wheelDynamics.tire() == null) {
      throw new IllegalArgumentException("车身、轮轴或接触参数无效");
    }

    double wear = underbody.axleHeight() - wheelDynamics.radius();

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

  private static boolean positive(double value) {
    return Double.isFinite(value) && value > 0;
  }

  private static boolean nonnegative(double value) {
    return Double.isFinite(value) && value >= 0;
  }
}
