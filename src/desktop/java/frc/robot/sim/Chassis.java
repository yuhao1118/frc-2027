// 6766 的机械输入与桌面压力试验。几何、质量与轮径由本车配置提供。
// 车身外廓、轴端惯量、滚阻和接触参数均为训练假设，绝不修改控制器配置。
package frc.robot.sim;

import frc.robot.subsystems.drive.DriveConfig;
import org.frcsim.ChassisSpec;
import org.frcsim.ChassisSpec.Wheel;

public final class Chassis {
  static final double LENGTH = .90;
  static final double WIDTH = .90;

  private Chassis() {}

  public static ChassisSpec of(DriveConfig config, String condition) {
    var d = config.drive();
    if (!d.motor().equals("KrakenX60") || !d.proLicensed())
      throw new IllegalArgumentException("年度适配需要 Kraken X60 FOC");
    double massScale = 1;
    double friction = d.friction();
    double radius = d.wheelRadiusMeters();
    switch (condition) {
      case "slick" -> friction *= .5;
      case "heavy" -> massScale = 1.2;
      case "worn" -> radius *= .98;
    }
    // 只估轮、齿轮和电机反射惯量。0.035 kg·m² 的官方独轮参数不用于另算车重的模型。
    return new ChassisSpec(
        d.massKg() * massScale,
        d.inertiaKgMetersSquared() * massScale,
        LENGTH,
        WIDTH,
        radius,
        .006,
        friction,
        .12,
        .4,
        .03,
        d.locations().stream().map(p -> new Wheel(p.getX(), p.getY(), .25)).toList());
  }
}
