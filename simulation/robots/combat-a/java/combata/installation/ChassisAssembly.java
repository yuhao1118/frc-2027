// 6766 的机械输入与桌面压力试验。几何、质量与轮径由本车配置提供。
// 车身外廓、轴端惯量、滚阻和接触参数均为训练假设，绝不修改控制器配置。
package combata.installation;

import combata.world.WorldOptions;
import combata.world.WorldOptions.Tires;
import frc.robot.generated.TunerConstants6766;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.ArrayList;
import java.util.List;
import org.frcsim.swerve.BrushTire;
import org.frcsim.swerve.ChassisSpec;
import org.frcsim.swerve.ChassisSpec.Part;
import org.frcsim.swerve.ChassisSpec.Steering;
import org.frcsim.swerve.ChassisSpec.Underbody;
import org.frcsim.swerve.ChassisSpec.Wheel;
import org.frcsim.swerve.ChassisSpec.WheelDynamics;
import org.wpilib.math.system.DCMotor;

public final class ChassisAssembly {
  // 轮心到车架外沿取本车模型，保险杠每侧外扩参考 1778 的 2025 公开模型。
  private static final double FRAME_OVERHANG = .066675;
  private static final double BUMPER_EXTENSION = .0889;

  private ChassisAssembly() {}

  public static ChassisSpec nominal(DriveConfig config) {
    return build(config, 1, new Tires(1, 0), .100);
  }

  public static ChassisSpec build(DriveConfig config, WorldOptions options) {
    double massScale = 1;
    if (options.condition().equals("heavy")) {
      massScale = 1.2;
    }
    return build(config, massScale, options.tires(), options.frameClearanceMm() / 1000);
  }

  static ChassisSpec build(
      DriveConfig config, double massScale, Tires tires, double clearanceMeters) {
    var model = config.model();
    var calibration = model.module();

    if (!config.hardware().motor().equals("KrakenX60") || !config.hardware().proLicensed()) {
      throw new IllegalArgumentException("年度适配需要 Kraken X60 FOC");
    }

    // Team 195 的转子与舵盘惯量估计。用本车减速比折到轴端，转子在每条轴上只加一次。
    double rotorInertia = 1.03e-4;
    double newWheelRadius = calibration.wheelRadiusMeters();
    double wheelInertia = .45 * newWheelRadius * newWheelRadius / 2;

    // 按本车舵轴的摩擦电压，折算静止时刚好能驱动关节的轴端转矩。
    var motor = DCMotor.getKrakenX60Foc(1);
    double frictionVolts = TunerConstants6766.FrontLeft.SteerFrictionVoltage;
    double steerDrag =
        motor.getTorque(motor.getCurrent(0, frictionVolts)) * calibration.steerRatio();
    var wheels = model.locations().stream().map(p -> new Wheel(p.getX(), p.getY())).toList();
    double inertia = model.inertiaKgMetersSquared() * massScale;
    double length = 2 * (wheels.getFirst().x() + FRAME_OVERHANG + BUMPER_EXTENSION);
    double width = 2 * (wheels.getFirst().y() + FRAME_OVERHANG + BUMPER_EXTENSION);
    var underside =
        Underbody.estimate(
            /* centerHeight= */ .20,
            newWheelRadius,
            inertia,
            length,
            width,
            /* friction= */ .20,
            hardware(wheels, clearanceMeters));

    var wheelDynamics =
        new WheelDynamics(
            newWheelRadius - tires.wearMm() / 1000,
            wheelInertia + rotorInertia * calibration.driveRatio() * calibration.driveRatio(),
            /* bearingDragNm= */ .12,
            new BrushTire(8000, 6000, .01, .012),
            model.friction() * tires.grip());
    var steering =
        new Steering(
            .003 + rotorInertia * calibration.steerRatio() * calibration.steerRatio(), steerDrag);
    var bumper = new Part("Bumper", 0, 0, length, width, .0508, .127);
    return new ChassisSpec(
        model.massKg() * massScale,
        inertia,
        bumper,
        /* bumperFriction= */ .4,
        underside,
        wheelDynamics,
        steering,
        wheels);
  }

  /** 以新轮平放为基准。车架与各角 MK5n 底板分别输入，改梁高不抬轮轴。 */
  private static List<Part> hardware(List<Wheel> wheels, double clearance) {
    var parts = new ArrayList<Part>();
    double band = .0254;
    double x = wheels.getFirst().x() + FRAME_OVERHANG;
    double y = wheels.getFirst().y() + FRAME_OVERHANG;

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
      double outerX = w.x() + sx * FRAME_OVERHANG;
      double outerY = w.y() + sy * FRAME_OVERHANG;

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
