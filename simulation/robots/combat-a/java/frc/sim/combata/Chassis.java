// 6766 的机械输入与桌面压力试验。几何、质量与轮径由本车配置提供。
// 车身外廓、轴端惯量、滚阻和接触参数均为训练假设，绝不修改控制器配置。
package frc.sim.combata;

import frc.robot.generated.TunerConstants6766;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.ArrayList;
import java.util.List;
import org.frcsim.physics.BrushTire;
import org.frcsim.physics.ChassisSpec;
import org.frcsim.physics.ChassisSpec.Part;
import org.frcsim.physics.ChassisSpec.Underbody;
import org.frcsim.physics.ChassisSpec.Wheel;
import org.wpilib.math.system.DCMotor;

public final class Chassis {
  static final double LENGTH = .90;
  static final double WIDTH = .90;

  private Chassis() {}

  public static ChassisSpec nominal(DriveConfig config) {
    return build(config, 1, 1, 0, .100);
  }

  static ChassisSpec of(DriveConfig config, WorldOptions options) {
    double mass = 1;
    if (options.condition().equals("heavy")) mass = 1.2;
    return build(
        config,
        mass,
        options.tires().grip(),
        options.tires().wearMm(),
        options.frameClearanceMm() / 1000);
  }

  static ChassisSpec build(
      DriveConfig config, double massScale, double grip, double wearMm, double clearance) {
    var d = config.drive();
    if (!d.motor().equals("KrakenX60") || !d.proLicensed())
      throw new IllegalArgumentException("年度适配需要 Kraken X60 FOC");
    // Team 195 的转子与舵盘惯量估计。用本车减速比折到轴端，转子在每条轴上只加一次。
    double rotor = 1.03e-4;
    double wheel = .45 * d.wheelRadiusMeters() * d.wheelRadiusMeters() / 2;
    // 按本车舵轴的摩擦电压，折算静止时刚好能驱动关节的轴端转矩。
    var motor = DCMotor.getKrakenX60Foc(1);
    double frictionVolts = TunerConstants6766.FrontLeft.SteerFrictionVoltage;
    double steerDrag = motor.getTorque(motor.getCurrent(0, frictionVolts)) * d.steerRatio();
    var wheels = d.locations().stream().map(p -> new Wheel(p.getX(), p.getY())).toList();
    double inertia = d.inertiaKgMetersSquared() * massScale;
    var underside =
        Underbody.estimate(
            .20, d.wheelRadiusMeters(), inertia, LENGTH, WIDTH, .20, hardware(wheels, clearance));
    return new ChassisSpec(
        d.massKg() * massScale,
        inertia,
        new Part("Bumper", 0, 0, LENGTH, WIDTH, .1265, .127),
        d.wheelRadiusMeters() - wearMm / 1000,
        wheel + rotor * d.driveRatio() * d.driveRatio(),
        d.friction() * grip,
        .12,
        .4,
        .003 + rotor * d.steerRatio() * d.steerRatio(),
        steerDrag,
        new BrushTire(8000, 6000, .01, .012),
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
