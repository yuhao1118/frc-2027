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
public record DriveConfig(String id, String calibrationVersion, DriveModel drive) {

  private static final String COMBAT_A_ID = "6766-A";
  private static final String COMBAT_B_ID = "12429-B";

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
    return testChassis(
        COMBAT_A_ID,
        TunerConstants6766.FrontLeft,
        TunerConstants6766.FrontRight,
        TunerConstants6766.BackLeft,
        TunerConstants6766.BackRight);
  }

  public static DriveConfig combatB() {
    return testChassis(
        COMBAT_B_ID,
        TunerConstants12429.FrontLeft,
        TunerConstants12429.FrontRight,
        TunerConstants12429.BackLeft,
        TunerConstants12429.BackRight);
  }

  private static DriveConfig testChassis(
      String id,
      SwerveModuleConstants<?, ?, ?> frontLeft,
      SwerveModuleConstants<?, ?, ?> frontRight,
      SwerveModuleConstants<?, ?, ?> backLeft,
      SwerveModuleConstants<?, ?, ?> backRight) {
    var locations =
        List.of(location(frontLeft), location(frontRight), location(backLeft), location(backRight));
    var model =
        new DriveModel(
            "KrakenX60",
            /* massKg= */ 46.2,
            /* inertiaKgMetersSquared= */ 10.11099365,
            frontLeft.WheelRadius,
            frontLeft.DriveMotorGearRatio,
            frontLeft.SteerMotorGearRatio,
            frontLeft.CouplingGearRatio,
            locations,
            /* maxVelocity= */ 5.21, // 驾驶限速，独立于轮组物理极速。
            frontLeft.SpeedAt12Volts,
            /* maxOmega= */ 12.22,
            /* friction= */ 1.2,
            frontLeft.SlipCurrent,
            /* maxSteerRate= */ 12,
            /* canFd= */ false,
            /* proLicensed= */ true);
    return new DriveConfig(id, "test-chassis-20261220", model);
  }

  void checkVehicle(Mode mode) {
    String vehicle =
        switch (mode) {
          case SIM, COMBAT_A -> COMBAT_A_ID;
          case COMBAT_B -> COMBAT_B_ID;
          case REPLAY -> throw new IllegalArgumentException("回放不装配设备");
        };

    if (!vehicle.equals(id)) {
      throw new IllegalArgumentException(mode + " 标定不匹配");
    }
  }

  private static Translation2d location(SwerveModuleConstants<?, ?, ?> module) {
    return new Translation2d(module.LocationX, module.LocationY);
  }
}
