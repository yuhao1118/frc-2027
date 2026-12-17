// 持有底盘控制与物理模型的不可变参数。
// 轮组几何与传动从官方生成常量读取，读取模型不会创建运动设备。
// Pro 授权默认开启；drive 与 steer 均用 Voltage+FOC。A/B 同型，B 复用 A 同型基线（非 B 实测）。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.generated.TunerConstants12429;
import frc.robot.generated.TunerConstants6766;
import frc.robot.subsystems.power.PowerProfile;
import java.util.List;
import java.util.OptionalDouble;
import org.wpilib.math.geometry.Translation2d;

/** 控制数据与硬件配置分离；原生设备由 Assembly 按模式在真实 IO 中创建。 */
public record DriveConfig(String id, String calibrationVersion, DriveModel drive) {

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
      case ELEVATOR_UP -> OptionalDouble.of(30);
      case CONSERVE -> OptionalDouble.of(16);
      case CRITICAL -> OptionalDouble.of(8);
    };
  }

  OptionalDouble steerLimit(PowerProfile profile) {
    return switch (profile) {
      case NORMAL, ELEVATOR_UP -> OptionalDouble.empty();
      case CONSERVE -> OptionalDouble.of(8);
      case CRITICAL -> OptionalDouble.of(6);
    };
  }

  /** CombatA 硬件参数（KrakenX60、几何/传动/ID/offset），实测迁移。 */
  public static DriveConfig combatA() {
    // FOC 数学模型；轮组几何/传动/打滑电流从生成常量读取。
    // Pro 授权开启；drive 与 steer 均用 Voltage+FOC。
    return new DriveConfig(
        "6766-A",
        "combat-a-2026-migrated",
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
            4.0,
            5.12,
            6,
            1.2,
            TunerConstants6766.FrontLeft.SlipCurrent,
            12,
            true,
            true));
  }

  /** CombatB 同型基线参数：与 A 同型号结构，复用 A 同型基线值（非 B 实测）。 */
  public static DriveConfig combatB() {
    // B 与 A 同型（KrakenX60），swerve-b.json 与 swerve.json 同结构，仅 team_number 不同。
    // 轮组几何、传动与打滑电流从 B 生成常量读取；逐车 encoder offset 入口独立。
    // 行走与转向均使用 Voltage+FOC。
    return new DriveConfig(
        "12429-B",
        "combat-b-same-type-baseline",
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
            4.0,
            5.12,
            6,
            1.2,
            TunerConstants12429.FrontLeft.SlipCurrent,
            12,
            true,
            true));
  }

  private static Translation2d location(SwerveModuleConstants<?, ?, ?> module) {
    return new Translation2d(module.LocationX, module.LocationY);
  }
}
