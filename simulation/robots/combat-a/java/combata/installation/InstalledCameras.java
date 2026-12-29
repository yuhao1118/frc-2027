// 实际支架偏移、视线遮挡和延迟只作用在虚拟镜头。标称外参和融合噪声始终由车上的读端决定。
// 每个主周期提交同一时刻的机身快照。相机也只由主线程创建和关闭。
package combata.installation;

import frc.robot.subsystems.vision.VisionAssembly.LimelightPort;
import frc.robot.subsystems.vision.VisionAssembly.PhotonPort;
import frc.robot.subsystems.vision.VisionAssembly.Port;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import java.util.List;
import limelight.LimelightCameraRig;
import org.photonvision.simulation.SimCameraProperties;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Timer;
import photonvision.ExposureCamera.Exposure;
import photonvision.PhotonCameraRig;

public final class InstalledCameras implements AutoCloseable {
  public interface Observer {
    void installed(Camera config, Transform3d actual, double jitterMs);

    void started(double time);

    void exposed(String name, Exposure frame);
  }

  private final PhotonCameraRig photons;
  private final LimelightCameraRig lights;
  private final Observer observer;
  private final String opticalCondition;
  private double start = Double.NaN;

  public InstalledCameras(
      List<Port> cameras,
      Field field,
      long seed,
      String condition,
      boolean streams,
      Observer observer) {
    this.observer = observer;
    opticalCondition = condition;
    photons = new PhotonCameraRig(field);
    lights = new LimelightCameraRig(field);

    try {
      int i = 0;

      for (var port : cameras) {
        switch (port) {
          case PhotonPort photon -> install(photon, seed + i++, streams);
          case LimelightPort light -> {
            observer.installed(light.config(), light.config().robotToCamera(), 0);
            lights.add(
                light.camera(),
                light.config().robotToCamera(),
                seed + light.config().name().hashCode());
          }
        }
      }
    } catch (RuntimeException | Error failure) {
      close();
      throw failure;
    }
  }

  private void install(PhotonPort port, long seed, boolean streams) {
    var config = port.config();
    var properties =
        new SimCameraProperties()
            .setCalibration(960, 720, Rotation2d.fromDegrees(100))
            .setCalibError(.08, .04)
            .setFPS(30)
            .setAvgLatencyMs(60);
    boolean left = config.name().equals("front-left");
    var mount = config.robotToCamera();
    double shift = 0;

    if (left && opticalCondition.equals("offset")) {
      shift = .020;
    }

    if (left && opticalCondition.equals("reverse")) {
      shift = -.020;
    }

    var actual =
        new Transform3d(mount.getX(), mount.getY() + shift, mount.getZ(), mount.getRotation());
    double jitterMs = 0;

    if (opticalCondition.equals("jitter")) {
      jitterMs = 8;
    }

    properties.setLatencyStdDevMs(jitterMs);
    observer.installed(config, actual, jitterMs);
    photons.add(
        port.camera(),
        actual,
        properties,
        seed,
        streams,
        6,
        time -> hidden(left, time),
        frame -> observer.exposed(config.name(), frame));
  }

  public Field2d debugField() {
    return photons.debugField();
  }

  public void update(Pose3d body) {
    photons.update(body);
    lights.update(body);
  }

  @Override
  public void close() {
    try (photons;
        lights) {
      // 逆序释放两个 SDK 的模拟端。
    }
  }

  private boolean hidden(boolean left, double exposure) {
    if (!RobotState.isEnabled()) {
      start = Double.NaN;
      return false;
    }

    if (Double.isNaN(start)) {
      start = Timer.getMonotonicTimestamp();
      observer.started(start);
    }

    return left
        && opticalCondition.equals("blind")
        && exposure >= start + .50
        && exposure < start + 1.20;
  }
}
