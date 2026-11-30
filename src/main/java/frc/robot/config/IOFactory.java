// 在 profile 与运行模式确定后创建底盘、相机和灯效 IO。
// 未知身份及未标定真实配置不创建运动硬件，仿真摆放独立于定位。
package frc.robot.config;

import frc.robot.Constants;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.lights.LightsIO;
import frc.robot.subsystems.lights.LightsIOCANdle;
import frc.robot.subsystems.lights.LightsIOSim;
import frc.robot.subsystems.vision.*;
import java.util.*;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** profile 与模式确定后，在这里创建底盘、相机和灯效 IO。 */
public final class IOFactory {
  private IOFactory() {}

  public static LightsIO lights(RuntimeIdentity identity) {
    if (identity.profile().isEmpty()) {
      return new LightsIO() {};
    }
    var config = identity.profile().get().lights();
    return switch (identity.mode()) {
      case REAL -> {
        if (identity.permitsHardware() && config.commissioned()) {
          yield new LightsIOCANdle(config);
        }
        yield new LightsIO() {};
      }
      case SIM -> new LightsIOSim(config);
      case REPLAY -> new LightsIO() {};
    };
  }

  public static DriveIO drive(RuntimeIdentity identity, DoubleSupplier clock) {
    if (identity.profile().isEmpty()) {
      return new DriveIO() {};
    }

    // 真实硬件许可先判定，SIM 才创建独立物理世界。
    return switch (identity.mode()) {
      case REAL -> {
        if (identity.permitsHardware()) {
          yield new DriveIOPhoenix(identity.profile().get());
        }
        yield new DriveIO() {};
      }
      case SIM -> {
        var profile = identity.profile().get();
        var sim = new DriveIOSim(profile, clock, Long.getLong("frc.sim.seed", 6766));
        // 初始物理摆放独立于定位重置和自动开始。
        String placement = System.getProperty("frc.sim.pose", "0,0,0");
        String[] values = placement.split(",");
        if (values.length != 3) {
          throw new IllegalArgumentException("frc.sim.pose requires x,y,yawDegrees");
        }
        sim.world()
            .place(
                new Pose2d(
                    Double.parseDouble(values[0]),
                    Double.parseDouble(values[1]),
                    Rotation2d.fromDegrees(Double.parseDouble(values[2]))),
                0);
        yield sim;
      }
      case REPLAY -> new DriveIO() {};
    };
  }

  public static VisionIO vision(
      RuntimeIdentity identity,
      Optional<Field> field,
      DriveIO driveIO,
      Drive drive,
      DoubleSupplier clock) {
    if (identity.profile().isEmpty()
        || field.isEmpty()
        || identity.mode() == Constants.Mode.REPLAY) {
      return new VisionIO() {};
    }
    var profile = identity.profile().get();
    // 用曝光时刻的历史融合朝向辅助解算，不能取相机交付时的当前朝向。
    DoubleFunction<Optional<Rotation2d>> heading = drive.localization()::sampleHeading;
    if (identity.mode() == Constants.Mode.SIM && driveIO instanceof DriveIOSim sim) {
      return new VisionIOPhotonVisionSim(
          profile, field.get(), sim.world(), clock, heading, Long.getLong("frc.sim.seed", 6766));
    }

    // 每台真实相机单独检查标定许可，再按后端创建 IO。
    var cameras = new ArrayList<VisionIO>();
    if (identity.permitsHardware()) {
      for (var camera : profile.cameras()) {
        if (!camera.commissioned()) {
          continue;
        }
        switch (camera.backend()) {
          case "PhotonVision" ->
              cameras.add(new VisionIOPhotonVision(camera, field.get(), heading));
          case "Limelight" -> cameras.add(new VisionIOLimelight(camera, clock));
          default ->
              throw new IllegalArgumentException("Unknown camera backend " + camera.backend());
        }
      }
    }
    return new VisionIOGroup(cameras);
  }
}
