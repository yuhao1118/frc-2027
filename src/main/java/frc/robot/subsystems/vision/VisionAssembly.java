// 按配置顺序装配相机读取端。实车和 SIM 共用读取逻辑，模拟设备使用隔离的名称。
// 只在 SIM 借出同一相机的句柄，关闭由读取端负责。回放只恢复记录的输入。
package frc.robot.subsystems.vision;

import frc.robot.Constants.Mode;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.limelight.VisionIOLimelight;
import frc.robot.subsystems.vision.photon.VisionIOPhotonVision;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;
import org.photonvision.PhotonCamera;
import org.wpilib.drivers.vision.limelight.Limelight;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Rotation2d;

public final class VisionAssembly {
  public sealed interface Port permits PhotonPort, LimelightPort {
    Camera config();
  }

  public record PhotonPort(Camera config, PhotonCamera camera) implements Port {}

  public record LimelightPort(Camera config, Limelight camera) implements Port {}

  public record Built(Vision vision, List<Port> ports) {}

  private VisionAssembly() {}

  public static Built create(
      Mode mode, VisionConfig config, Field field, Drive drive, DoubleSupplier clock) {
    var ports = new ArrayList<Port>();
    var io = readers(mode, config, field, drive::sampleHeading, ports);

    try {
      return new Built(new Vision(io, field, drive, clock), List.copyOf(ports));
    } catch (RuntimeException | Error failure) {
      io.close();
      throw failure;
    }
  }

  static VisionIO readers(
      Mode mode,
      VisionConfig config,
      Field field,
      DoubleFunction<Optional<Rotation2d>> heading,
      List<Port> ports) {
    if (mode == Mode.REPLAY) {
      return new VisionIO() {};
    }

    var readers = new ArrayList<VisionIO>();

    try {
      for (var camera : config.cameras()) {
        String name = camera.deviceName();

        if (mode == Mode.SIM) {
          name = "sim-" + config.id() + "-" + camera.name();
        }

        switch (camera.backend()) {
          case PHOTONVISION -> {
            var device = new PhotonCamera(name);

            try {
              readers.add(new VisionIOPhotonVision(device, camera, field, heading));
            } catch (RuntimeException | Error failure) {
              device.close();
              throw failure;
            }

            if (mode == Mode.SIM) {
              ports.add(new PhotonPort(camera, device));
            }
          }
          case LIMELIGHT -> {
            var device = new Limelight(name);

            try {
              readers.add(new VisionIOLimelight(device, camera, field));
            } catch (RuntimeException | Error failure) {
              device.close();
              throw failure;
            }

            if (mode == Mode.SIM) {
              ports.add(new LimelightPort(camera, device));
            }
          }
        }
      }

      return new VisionIOGroup(readers);
    } catch (RuntimeException | Error failure) {
      for (var reader : readers) {
        reader.close();
      }

      throw failure;
    }
  }
}
