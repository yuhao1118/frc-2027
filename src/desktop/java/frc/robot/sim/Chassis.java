// 6766 的机械输入与桌面压力试验。几何、质量与轮径由本车配置提供。
// 车身外廓、轴端惯量、滚阻和接触参数均为训练假设，绝不修改控制器配置。
package frc.robot.sim;

import frc.robot.sim.WorldOptions.Tires;
import frc.robot.subsystems.drive.DriveConfig;
import org.frcsim.ChassisSpec;
import org.frcsim.ChassisSpec.Wheel;

public final class Chassis {
  static final double LENGTH = .90;
  static final double WIDTH = .90;

  private Chassis() {}

  public static ChassisSpec nominal(DriveConfig config) {
    return build(config, 1, Tires.NEW);
  }

  static ChassisSpec of(DriveConfig config, WorldOptions options) {
    double massScale = 1;
    if (options.condition().equals("heavy")) massScale = 1.2;
    return build(config, massScale, options.tires());
  }

  private static ChassisSpec build(DriveConfig config, double massScale, Tires tires) {
    var d = config.drive();
    if (!d.motor().equals("KrakenX60") || !d.proLicensed())
      throw new IllegalArgumentException("年度适配需要 Kraken X60 FOC");
    // 只估轮、齿轮和电机反射惯量。0.035 kg·m² 的官方独轮参数不用于另算车重的模型。
    return new ChassisSpec(
        d.massKg() * massScale,
        d.inertiaKgMetersSquared() * massScale,
        LENGTH,
        WIDTH,
        d.wheelRadiusMeters() - tires.wearMm() / 1000,
        .006,
        d.friction() * tires.grip(),
        .12,
        .4,
        .03,
        d.locations().stream().map(p -> new Wheel(p.getX(), p.getY(), .25)).toList());
  }
}
