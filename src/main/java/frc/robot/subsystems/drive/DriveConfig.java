// 持有底盘控制与物理模型的不可变参数。
// 轮组几何与传动从官方生成常量读取，读取模型不会创建运动设备。
// 开题前两队使用同一台实测底盘，分开配置便于新车装配后独立标定。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.Constants.Mode;
import frc.robot.generated.TunerConstants12429;
import frc.robot.generated.TunerConstants6766;
import frc.robot.subsystems.power.PowerProfile;
import java.util.List;
import java.util.OptionalDouble;
import org.wpilib.math.geometry.Translation2d;

/** 控制数据与硬件配置分离；原生设备由 Assembly 按模式在真实 IO 中创建。 */
public record DriveConfig(
    String id, String calibrationVersion, DriveModel drive, DriveControl control) {

  /** SI 单位的控制与物理参数；轮组平移固定按 FL/FR/BL/BR。 */
  public record DriveModel(
      String motor,
      double massKg,
      double inertiaKgMetersSquared,
      double wheelRadiusMeters,
      double driveRatio,
      double steerRatio,
      double couplingRatio,
      List<Translation2d> locations,
      double maxVelocity,
      double maxModuleVelocity,
      double maxOmega,
      double friction,
      double slipCurrentAmps,
      double maxSteerRate,
      boolean canFd,
      // 表示请求 FOC。电压模式下未授权的设备会自动回退。
      boolean proLicensed) {
    public DriveModel {
      locations = List.copyOf(locations);
    }

    public Translation2d[] moduleTranslations() {
      return locations.toArray(Translation2d[]::new);
    }

    public double odometryHz() {
      if (canFd) {
        return 250;
      }
      return 100;
    }
  }

  /** 每台行走电机的候选供电上限，空值表示恢复原组。 */
  OptionalDouble driveLimit(PowerProfile profile) {
    return switch (profile) {
      case NORMAL -> OptionalDouble.empty();
      case ELEVATOR_UP, CONSERVE -> OptionalDouble.of(40);
      case CRITICAL -> OptionalDouble.of(30);
    };
  }

  OptionalDouble steerLimit(PowerProfile profile) {
    return switch (profile) {
      case NORMAL, ELEVATOR_UP -> OptionalDouble.empty();
      case CONSERVE -> OptionalDouble.of(8);
      case CRITICAL -> OptionalDouble.of(6);
    };
  }

  public static DriveConfig combatA() {
    return new DriveConfig(
        "6766-A",
        "test-chassis-20261220",
        new DriveModel(
            "KrakenX60",
            46.2,
            10.11099365,
            TunerConstants6766.FrontLeft.WheelRadius,
            TunerConstants6766.FrontLeft.DriveMotorGearRatio,
            TunerConstants6766.FrontLeft.SteerMotorGearRatio,
            TunerConstants6766.FrontLeft.CouplingGearRatio,
            List.of(
                location(TunerConstants6766.FrontLeft),
                location(TunerConstants6766.FrontRight),
                location(TunerConstants6766.BackLeft),
                location(TunerConstants6766.BackRight)),
            5.21,
            5.21,
            12.22,
            1.2,
            TunerConstants6766.FrontLeft.SlipCurrent,
            12,
            false,
            true),
        DriveControl.voltage());
  }

  /** 桌面覆盖只在建车前读取，不改变生成常量、实车选择或回放源。 */
  public static DriveConfig simulation() {
    var base = combatA();
    var sim =
        new DriveConfig(base.id, base.calibrationVersion, base.drive, base.control.forSimulation());
    sim.control.check(Mode.SIM, sim);
    return sim;
  }

  public static DriveConfig combatB() {
    return new DriveConfig(
        "12429-B",
        "test-chassis-20261220",
        new DriveModel(
            "KrakenX60",
            46.2,
            10.11099365,
            TunerConstants12429.FrontLeft.WheelRadius,
            TunerConstants12429.FrontLeft.DriveMotorGearRatio,
            TunerConstants12429.FrontLeft.SteerMotorGearRatio,
            TunerConstants12429.FrontLeft.CouplingGearRatio,
            List.of(
                location(TunerConstants12429.FrontLeft),
                location(TunerConstants12429.FrontRight),
                location(TunerConstants12429.BackLeft),
                location(TunerConstants12429.BackRight)),
            5.21,
            5.21,
            12.22,
            1.2,
            TunerConstants12429.FrontLeft.SlipCurrent,
            12,
            false,
            true),
        DriveControl.voltage());
  }

  private static Translation2d location(SwerveModuleConstants<?, ?, ?> module) {
    return new Translation2d(module.LocationX, module.LocationY);
  }
}
