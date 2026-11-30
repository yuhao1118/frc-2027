// 定义不可变机器人参数，并在配置边界校验几何、设备与相机数据。
// 全部采用 SI 单位，不包含原生设备或可变控制器。
package frc.robot.config;

import com.google.gson.Gson;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.HashSet;
import java.util.HexFormat;
import java.util.List;
import org.wpilib.math.geometry.Translation2d;

/** 不可变、SI 单位的机器人定义；不含 CAN 类、设备实例或可变控制器。 */
public record RobotProfile(
    String id,
    String calibrationVersion,
    boolean commissioned,
    DriveModel drive,
    List<ModuleCalibration> modules,
    List<Camera> cameras,
    LightsConfig lights,
    String fieldLayout) {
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

  public record Camera(
      String name,
      String backend,
      boolean commissioned,
      double x,
      double y,
      double z,
      double roll,
      double pitch,
      double yaw) {
    public Camera {
      if (name == null
          || name.isBlank()
          || !List.of("PhotonVision", "Limelight").contains(backend)) {
        throw new IllegalArgumentException("Camera identity");
      }
      for (double v : new double[] {x, y, z, roll, pitch, yaw}) {
        if (!Double.isFinite(v)) {
          throw new IllegalArgumentException("Camera extrinsic");
        }
      }
      if (z <= 0) {
        throw new IllegalArgumentException("Camera height");
      }
    }
  }

  public record Region(String name, int start, int count, boolean reversed, int animationSlot) {
    public Region {
      if (name == null
          || name.isBlank()
          || start < 0
          || count <= 0
          || start + count > 400
          || animationSlot < 0
          || animationSlot > 7) {
        throw new IllegalArgumentException("LED region");
      }
    }
  }

  public record LightsConfig(
      int canId,
      String canBus,
      boolean commissioned,
      double brightness,
      String channelOrder,
      List<Region> regions) {
    public LightsConfig {
      regions = List.copyOf(regions);
      if (brightness < 0 || brightness > 1 || !Double.isFinite(brightness)) {
        throw new IllegalArgumentException("Brightness");
      }
      var used = new HashSet<Integer>();
      var names = new HashSet<String>();
      var slots = new HashSet<Integer>();
      if (canId < 0
          || canId > 62
          || canBus == null
          || !List.of("RGB", "RBG", "GRB", "GBR", "BRG", "BGR", "RGBW").contains(channelOrder)) {
        throw new IllegalArgumentException("Lights hardware configuration");
      }
      for (var r : regions) {
        if (!names.add(r.name()) || !slots.add(r.animationSlot())) {
          throw new IllegalArgumentException("Duplicate LED region or animation slot");
        }
        for (int n = r.start; n < r.start + r.count; n++) {
          if (!used.add(n)) {
            throw new IllegalArgumentException("Overlapping LED regions");
          }
        }
      }
    }
  }

  public RobotProfile {
    if (id == null
        || id.isBlank()
        || calibrationVersion == null
        || drive == null
        || lights == null) {
      throw new IllegalArgumentException("Incomplete robot profile");
    }

    // 冻结配置集合，再检查同一总线的设备冲突和相机名称唯一性。
    modules = List.copyOf(modules);
    cameras = List.copyOf(cameras);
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
    if (lights.canBus().equals(drive.canBus()) && ids.contains(lights.canId())) {
      throw new IllegalArgumentException("Lights CAN ID overlaps drivetrain");
    }
    if (cameras.stream().map(Camera::name).distinct().count() != cameras.size()) {
      throw new IllegalArgumentException("Duplicate camera name");
    }

    if (fieldLayout == null
        || fieldLayout.isBlank()
        || fieldLayout.startsWith("/")
        || fieldLayout.contains("..")) {
      throw new IllegalArgumentException("Field layout must be deploy-relative");
    }
  }

  public String json() {
    return new Gson().toJson(this);
  }

  public String checksum() {
    return sha256(json());
  }

  public String modelChecksum() {
    return sha256(new Gson().toJson(drive));
  }

  public static RobotProfile fromJson(String json) {
    RobotProfile profile;
    try {
      profile = new Gson().fromJson(json, RobotProfile.class);
    } catch (RuntimeException e) {
      // 外部日志恢复包含 record 构造校验，Gson 可能以 RuntimeException 包装失败。
      throw new IllegalArgumentException("Invalid saved profile", e);
    }
    if (profile == null) {
      throw new IllegalArgumentException("Invalid saved profile: expected an object");
    }
    return profile;
  }

  public static String sha256(String data) {
    try {
      return HexFormat.of()
          .formatHex(
              MessageDigest.getInstance("SHA-256").digest(data.getBytes(StandardCharsets.UTF_8)));
    } catch (NoSuchAlgorithmException e) {
      throw new IllegalStateException("Required SHA-256 algorithm unavailable", e);
    }
  }
}
