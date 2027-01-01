// 按配置顺序装配相机读取端。实车和 SIM 共用读取逻辑，模拟设备使用隔离的名称。
// 只在 SIM 借出同一相机的句柄，关闭由读取端负责。回放只恢复记录的输入。
package frc.robot.subsystems.vision;

import frc.robot.Constants.Mode;
import frc.robot.robotstate.ObstacleState;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.VisionConfig.Detection;
import frc.robot.subsystems.vision.limelight.VisionIOLimelight;
import frc.robot.subsystems.vision.photon.VisionIOPhotonVision;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonCamera;
import org.wpilib.drivers.vision.limelight.Limelight;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.system.Timer;

public final class VisionAssembly {
  public sealed interface Port permits PhotonPort, LimelightPort {
    Camera config();
  }

  public record PhotonPort(Camera config, PhotonCamera camera) implements Port {}

  public record LimelightPort(Camera config, Limelight camera) implements Port {}

  public record Built(Vision vision, List<Port> ports) {}

  private VisionAssembly() {}

  /** 空名称表示未安装。回放时从启动输入恢复相机外参和模型定义。 */
  @AutoLog
  public static class ObjectCameraInputs {
    public String name = "";
    public Transform3d robotToCamera = Transform3d.ZERO;
    public Detection parameters = VisionConfig.PRACTICE_BUMPER;

    void read(Camera camera) {
      name = camera.name();
      robotToCamera = camera.robotToCamera();
      parameters = camera.detection().orElseThrow();
    }
  }

  public static Built create(
      Mode mode,
      VisionConfig config,
      Field field,
      Drive drive,
      PoseState poseState,
      ObstacleState obstacles) {
    if (mode == Mode.SIM && Boolean.getBoolean("frc.sim.vision.robots")) {
      config = config.withPracticeRobotCamera();
    }
    if (mode == Mode.SIM) {
      String condition = System.getProperty("frc.sim.condition", "");
      if (condition.equals("pickup") || condition.equals("pickup-lost")) {
        config = config.withPracticeFuelCamera();
      }
    }

    var robots = new ObjectCameraInputsAutoLogged();
    var fuel = new ObjectCameraInputsAutoLogged();
    if (mode != Mode.REPLAY) {
      for (var camera : config.cameras()) {
        if (camera.robotDetection().isPresent()) {
          robots.read(camera);
        }
        if (camera.fuelDetection().isPresent()) {
          fuel.read(camera);
        }
      }
    }
    Logger.processInputs("Vision/RobotCamera", robots);
    Logger.processInputs("Vision/FuelCamera", fuel);
    var detector = new ObjectDetector(field, robots, fuel, poseState, obstacles);
    var ports = new ArrayList<Port>();
    var io = readers(mode, config, field, drive::sampleHeading, ports);

    try {
      return new Built(
          new Vision(io, field, drive, Timer::getTimestamp, detector), List.copyOf(ports));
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
