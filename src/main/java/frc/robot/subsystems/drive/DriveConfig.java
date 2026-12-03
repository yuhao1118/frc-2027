// 持有底盘控制与独立物理模型的不可变参数，以及 A/B 标定状态。
// 轮组几何与传动从官方生成常量读取，读取模型不会创建运动设备。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.generated.TunerConstants12429;
import frc.robot.generated.TunerConstants6766;
import java.util.List;
import org.wpilib.math.geometry.Translation2d;

/** 控制数据与硬件配置分离；原生设备由 Assembly 许可后在真实 IO 中创建。 */
public record DriveConfig(
    String id, String calibrationVersion, boolean commissioned, DriveModel drive) {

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

  /** CombatA 尚未标定，禁止创建真实运动硬件。 */
  public static DriveConfig combatA() {
    return new DriveConfig(
        "6766-A",
        "example-unmeasured-v1",
        false,
        model(
            TunerConstants6766.FrontLeft,
            TunerConstants6766.FrontRight,
            TunerConstants6766.BackLeft,
            TunerConstants6766.BackRight));
  }

  /** CombatB 使用独立标准输入；当前同样是未测量示例。 */
  public static DriveConfig combatB() {
    return new DriveConfig(
        "12429-B",
        "example-unmeasured-v1",
        false,
        model(
            TunerConstants12429.FrontLeft,
            TunerConstants12429.FrontRight,
            TunerConstants12429.BackLeft,
            TunerConstants12429.BackRight));
  }

  private static DriveModel model(
      SwerveModuleConstants<?, ?, ?> frontLeft,
      SwerveModuleConstants<?, ?, ?> frontRight,
      SwerveModuleConstants<?, ?, ?> backLeft,
      SwerveModuleConstants<?, ?, ?> backRight) {
    // 共享几何读取有效硬件来源；质量、惯量和驾驶限制仍是待实测的 Java 控制数据。
    return new DriveModel(
        "Falcon500",
        54,
        6.0,
        frontLeft.WheelRadius,
        frontLeft.DriveMotorGearRatio,
        frontLeft.SteerMotorGearRatio,
        frontLeft.CouplingGearRatio,
        List.of(location(frontLeft), location(frontRight), location(backLeft), location(backRight)),
        4.0,
        frontLeft.SpeedAt12Volts,
        6,
        1.2,
        frontLeft.SlipCurrent,
        12,
        true,
        false);
  }

  private static Translation2d location(SwerveModuleConstants<?, ?, ?> module) {
    return new Translation2d(module.LocationX, module.LocationY);
  }
}
