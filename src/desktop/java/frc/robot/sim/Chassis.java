// 6766 的机械输入与桌面压力试验。几何、质量与轮径由本车配置提供。
// 车身外廓、轴端惯量、滚阻和接触参数均为训练假设，绝不修改控制器配置。
package frc.robot.sim;

import frc.robot.sim.WorldOptions.Tires;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.ArrayList;
import java.util.List;
import org.frcsim.ChassisSpec;
import org.frcsim.ChassisSpec.Part;
import org.frcsim.ChassisSpec.Underbody;
import org.frcsim.ChassisSpec.Wheel;

public final class Chassis {
  static final double LENGTH = .90;
  static final double WIDTH = .90;

  private Chassis() {}

  public static ChassisSpec nominal(DriveConfig config) {
    return build(config, 1, Tires.NEW, .100);
  }

  static ChassisSpec of(DriveConfig config, WorldOptions options) {
    double massScale = 1;
    if (options.condition().equals("heavy")) massScale = 1.2;
    return build(config, massScale, options.tires(), options.frameClearanceMm() / 1000);
  }

  private static ChassisSpec build(
      DriveConfig config, double massScale, Tires tires, double clearance) {
    var d = config.drive();
    if (!d.motor().equals("KrakenX60") || !d.proLicensed())
      throw new IllegalArgumentException("年度适配需要 Kraken X60 FOC");
    // 只估轮、齿轮和电机反射惯量。0.035 kg·m² 的官方独轮参数不用于另算车重的模型。
    var wheels = d.locations().stream().map(p -> new Wheel(p.getX(), p.getY(), .25)).toList();
    double inertia = d.inertiaKgMetersSquared() * massScale;
    var underside =
        Underbody.estimate(
            .20, d.wheelRadiusMeters(), inertia, LENGTH, WIDTH, .20, hardware(wheels, clearance));
    return new ChassisSpec(
        d.massKg() * massScale,
        inertia,
        LENGTH,
        WIDTH,
        d.wheelRadiusMeters() - tires.wearMm() / 1000,
        .006,
        d.friction() * tires.grip(),
        .12,
        .4,
        .03,
        wheels,
        underside);
  }

  /** 以新轮平放为基准。车架与各角 MK5n 底板分别输入，改梁高不抬轮轴。 */
  private static List<Part> hardware(List<Wheel> wheels, double clearance) {
    var parts = new ArrayList<Part>();
    double overhang = .066675;
    double band = .0254;
    double x = wheels.getFirst().x() + overhang;
    double y = wheels.getFirst().y() + overhang;
    parts.add(new Part("LeftRail", 0, y - band / 2, 2 * x, band, clearance, .0508));
    parts.add(new Part("RightRail", 0, -y + band / 2, 2 * x, band, clearance, .0508));
    parts.add(new Part("FrontRail", x - band / 2, 0, band, 2 * (y - band), clearance, .0508));
    parts.add(new Part("RearRail", -x + band / 2, 0, band, 2 * (y - band), clearance, .0508));

    // 每角两条短边组成 L 形，端部不重复。方形外包未包含孔和倒角。
    var corners = List.of("FL", "FR", "BL", "BR");
    double length = .15875;
    double bottom = .0365125;
    double thickness = .00794;
    for (int i = 0; i < wheels.size(); i++) {
      var w = wheels.get(i);
      double sx = Math.signum(w.x());
      double sy = Math.signum(w.y());
      double outerX = w.x() + sx * overhang;
      double outerY = w.y() + sy * overhang;
      parts.add(
          new Part(
              corners.get(i) + "Side",
              outerX - sx * length / 2,
              outerY - sy * band / 2,
              length,
              band,
              bottom,
              thickness));
      parts.add(
          new Part(
              corners.get(i) + "End",
              outerX - sx * band / 2,
              outerY - sy * (length + band) / 2,
              band,
              length - band,
              bottom,
              thickness));
    }
    return parts;
  }
}
