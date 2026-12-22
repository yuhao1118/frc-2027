// 按运行模式选择视觉 IO，把合格观测交给底盘的位姿估计器。
// 回放不创建相机；所有模式共用容器传入的场地，仿真从模型位姿供应者曝光。
package frc.robot.subsystems.vision;

import frc.robot.Constants.Mode;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.vision.VisionConfig.Backend;
import frc.robot.subsystems.vision.limelight.VisionIOLimelight;
import frc.robot.subsystems.vision.limelight.VisionIOLimelightSim;
import frc.robot.subsystems.vision.photon.VisionIOPhotonVision;
import frc.robot.subsystems.vision.photon.VisionIOPhotonVisionSim;
import frc.robot.subsystems.vision.photon.VisionIOPhotonVisionSim.Factory;
import java.util.ArrayList;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
import java.util.function.Supplier;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;

/** 视觉装配：模式决定 IO，合格观测交给底盘的位姿估计器。 */
public final class VisionAssembly {
  private VisionAssembly() {}

  public static Vision create(
      Mode mode,
      VisionConfig config,
      Field field,
      DriveIO driveIO,
      Drive drive,
      DoubleSupplier clock,
      Factory cameras) {
    return new Vision(ioFor(mode, config, field, driveIO, drive, cameras), field, drive, clock);
  }

  private static VisionIO ioFor(
      Mode mode, VisionConfig config, Field field, DriveIO driveIO, Drive drive, Factory cameras) {
    // 用曝光时刻的历史航向辅助解算，不能用相机交付时的当前朝向。
    DoubleFunction<Optional<Rotation2d>> heading = drive::sampleHeading;
    return switch (mode) {
      case COMBAT_A, COMBAT_B -> realIO(config, field, heading);
      case SIM -> {
        if (driveIO instanceof DriveIOSim sim) {
          yield simIO(
              config,
              field,
              sim::modelPose3d,
              sim::placements,
              heading,
              Long.getLong("frc.sim.seed", 6766),
              cameras);
        }
        yield new VisionIO() {};
      }
      case REPLAY -> new VisionIO() {};
    };
  }

  static VisionIO realIO(
      VisionConfig config, Field field, DoubleFunction<Optional<Rotation2d>> heading) {
    var readers = new ArrayList<VisionIO>();
    for (var camera : config.cameras()) {
      switch (camera.backend()) {
        case PHOTONVISION -> readers.add(new VisionIOPhotonVision(camera, field, heading));
        case LIMELIGHT -> readers.add(new VisionIOLimelight(camera, field));
      }
    }
    return new VisionIOGroup(readers);
  }

  static VisionIO simIO(
      VisionConfig config,
      Field field,
      Supplier<Pose3d> modelPose,
      IntSupplier placements,
      DoubleFunction<Optional<Rotation2d>> heading,
      long seed) {
    return simIO(
        config, field, modelPose, placements, heading, seed, VisionIOPhotonVisionSim.STANDARD);
  }

  private static VisionIO simIO(
      VisionConfig config,
      Field field,
      Supplier<Pose3d> modelPose,
      IntSupplier placements,
      DoubleFunction<Optional<Rotation2d>> heading,
      long seed,
      Factory cameras) {
    // PhotonVision 的全部镜头共用同一个模拟场地。每台 Limelight 自己发布模拟帧。
    var groups = new ArrayList<VisionIO>();
    var photon =
        config.cameras().stream()
            .filter(camera -> camera.backend() == Backend.PHOTONVISION)
            .toList();
    if (!photon.isEmpty()) {
      groups.add(
          new VisionIOPhotonVisionSim(
              new VisionConfig(config.id(), photon),
              field,
              modelPose,
              placements,
              heading,
              seed,
              cameras));
    }
    for (var camera : config.cameras()) {
      if (camera.backend() == Backend.LIMELIGHT) {
        groups.add(
            new VisionIOLimelightSim(
                config.id(),
                camera,
                field,
                modelPose,
                placements,
                seed + camera.name().hashCode()));
      }
    }
    if (groups.size() == 1) {
      return groups.getFirst();
    }
    return new VisionIOGroup(groups);
  }
}
