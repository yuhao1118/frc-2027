// 持有底盘模块的驱动模型、轮组标定及 A/B 差异，并提供模块配置的日志记录与恢复。
// 全部 SI 单位，不含原生设备或可变控制器；代号与 commissioning 由装配层判定。
package frc.robot.subsystems.drive;

import com.google.gson.Gson;
import frc.robot.generated.SwerveSimulationConstants;
import frc.robot.util.Checksums;
import java.util.HashSet;
import java.util.List;
import org.wpilib.math.geometry.Translation2d;

/** 不可变、SI 单位的底盘配置；不含 CAN 类、设备实例或可变控制器。 */
public record DriveConfig(
    String id,
    String calibrationVersion,
    boolean commissioned,
    DriveModel drive,
    List<ModuleCalibration> modules) {

  /** 驱动模型：质量、几何、传动、增益与 IMU 安装；模块平移按 FL/FR/BL/BR。 */
  public record DriveModel(
      String motor,
      double massKg,
      double inertiaKgMetersSquared,
      double wheelRadiusMeters,
      double driveRatio,
      double steerRatio,
      double couplingRatio,
      double wheelbaseMeters,
      double trackwidthMeters,
      double maxVelocity,
      double maxModuleVelocity,
      double maxOmega,
      double friction,
      double slipCurrentAmps,
      double maxSteerRate,
      boolean canFd,
      String canBus,
      int pigeonId,
      double pigeonYawDegrees,
      double pigeonPitchDegrees,
      double pigeonRollDegrees,
      double driveKP,
      double driveKS,
      double driveKV,
      double steerKP,
      double steerKD,
      boolean proLicensed) {
    public DriveModel {
      // 先检查模型名称与正值物理量，再检查 CAN 配置及有限标定值。
      if (!"Falcon500".equals(motor) && !"KrakenX60".equals(motor)) {
        throw new IllegalArgumentException("Unsupported motor " + motor);
      }
      for (double value :
          new double[] {
            massKg,
            inertiaKgMetersSquared,
            wheelRadiusMeters,
            driveRatio,
            steerRatio,
            wheelbaseMeters,
            trackwidthMeters,
            maxVelocity,
            maxOmega,
            maxModuleVelocity,
            friction,
            slipCurrentAmps,
            maxSteerRate
          }) {
        if (!Double.isFinite(value) || value <= 0) {
          throw new IllegalArgumentException("Invalid drive model");
        }
      }

      if (maxVelocity > maxModuleVelocity) {
        throw new IllegalArgumentException("Driver limit exceeds module speed");
      }
      if (canBus == null || !Double.isFinite(couplingRatio) || pigeonId < 0 || pigeonId > 62) {
        throw new IllegalArgumentException("Invalid CAN/coupling");
      }

      for (double value :
          new double[] {
            pigeonYawDegrees,
            pigeonPitchDegrees,
            pigeonRollDegrees,
            driveKP,
            driveKS,
            driveKV,
            steerKP,
            steerKD
          }) {
        if (!Double.isFinite(value)) {
          throw new IllegalArgumentException("Nonfinite calibration");
        }
      }
      if (driveKP < 0 || driveKS < 0 || driveKV < 0 || steerKP < 0 || steerKD < 0) {
        throw new IllegalArgumentException("Negative gain");
      }
    }

    public Translation2d[] moduleTranslations() {
      return new Translation2d[] {
        new Translation2d(wheelbaseMeters / 2, trackwidthMeters / 2),
        new Translation2d(wheelbaseMeters / 2, -trackwidthMeters / 2),
        new Translation2d(-wheelbaseMeters / 2, trackwidthMeters / 2),
        new Translation2d(-wheelbaseMeters / 2, -trackwidthMeters / 2)
      };
    }

    public double odometryHz() {
      if (canFd) {
        return 250;
      }
      return 100;
    }
  }

  /** 模块顺序 FL、FR、BL、BR；偏移以转数表示，原生反转显式保留。 */
  public record ModuleCalibration(
      int driveId,
      int steerId,
      int encoderId,
      double offsetRotations,
      boolean driveInverted,
      boolean steerInverted,
      boolean encoderInverted) {
    public ModuleCalibration {
      for (int id : new int[] {driveId, steerId, encoderId}) {
        if (id < 0 || id > 62) {
          throw new IllegalArgumentException("Module CAN ID");
        }
      }
      if (!Double.isFinite(offsetRotations) || Math.abs(offsetRotations) > .5) {
        throw new IllegalArgumentException("Encoder offset must be in [-.5,.5] rotations");
      }
    }
  }

  public DriveConfig {
    if (id == null || id.isBlank() || calibrationVersion == null || drive == null) {
      throw new IllegalArgumentException("Incomplete drive config");
    }

    // 冻结配置集合，再检查同一总线的设备冲突。
    modules = List.copyOf(modules);
    if (modules.size() != 4) {
      throw new IllegalArgumentException("Four modules required");
    }
    var ids = new HashSet<Integer>();
    ids.add(drive.pigeonId());
    for (var m : modules) {
      for (int device : new int[] {m.driveId(), m.steerId(), m.encoderId()}) {
        if (!ids.add(device)) {
          throw new IllegalArgumentException("Duplicate drivetrain CAN ID");
        }
      }
    }
  }

  public String json() {
    return new Gson().toJson(this);
  }

  public String checksum() {
    return Checksums.sha256(json());
  }

  public String modelChecksum() {
    return Checksums.sha256(new Gson().toJson(drive));
  }

  public static DriveConfig fromJson(String json) {
    DriveConfig config;
    try {
      config = new Gson().fromJson(json, DriveConfig.class);
    } catch (RuntimeException e) {
      // 外部日志恢复包含 record 构造校验，Gson 可能以 RuntimeException 包装失败。
      throw new IllegalArgumentException("Invalid saved drive config", e);
    }
    if (config == null) {
      throw new IllegalArgumentException("Invalid saved drive config: expected an object");
    }
    return config;
  }

  /** CombatA 底盘配置；当前为未标定示例，commissioning 后替换实测值。 */
  public static DriveConfig combatA() {
    return create("6766-A", "example-unmeasured-v1");
  }

  /** CombatB 底盘配置；参数未齐，保持未配置，不创建真实硬件。 */
  public static DriveConfig combatB() {
    return create("12429-B", "example-unmeasured-v1");
  }

  private static DriveConfig create(String id, String calibrationVersion) {
    return new DriveConfig(id, calibrationVersion, false, exampleDriveModel(), exampleModules());
  }

  // 共享几何来自生成输入；质量、惯量与限速是 CombatA 待实测的差异。
  private static DriveModel exampleDriveModel() {
    return new DriveModel(
        "Falcon500",
        54,
        6.0,
        SwerveSimulationConstants.WHEEL_RADIUS,
        SwerveSimulationConstants.DRIVE_RATIO,
        SwerveSimulationConstants.TURN_RATIO,
        0,
        SwerveSimulationConstants.WHEELBASE,
        SwerveSimulationConstants.TRACKWIDTH,
        4.0,
        4.7,
        6,
        1.2,
        80,
        12,
        true,
        "can_s1",
        13,
        0,
        0,
        0,
        0.2,
        0,
        0.124,
        100,
        0.5,
        false);
  }

  private static List<ModuleCalibration> exampleModules() {
    return List.of(
        new ModuleCalibration(1, 2, 3, 0, false, false, false),
        new ModuleCalibration(4, 5, 6, 0, false, false, false),
        new ModuleCalibration(7, 8, 9, 0, false, false, false),
        new ModuleCalibration(10, 11, 12, 0, false, false, false));
  }
}
