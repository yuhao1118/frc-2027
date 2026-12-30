// 使用官方相机系统按曝光历史投影。每台相机只发布帧，原设备句柄由读端持有。
// 多个 PhotonVision 镜头共用场地和机身历史。预热不消耗正式曝光的随机序列。
package photonvision;

import java.util.ArrayList;
import java.util.function.Consumer;
import java.util.function.DoublePredicate;
import org.photonvision.PhotonCamera;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.simulation.VisionTargetSim;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.TelemetryRegistry;
import photonvision.ExposureCamera.Exposure;

public final class PhotonCameraRig implements AutoCloseable {
  private static boolean registered;

  private final Field field;
  private final VisionSystemSim photon = new VisionSystemSim("main");

  public PhotonCameraRig(Field field) {
    this.field = field;
    photon.addAprilTags(field);

    // 仿真进程只注册一次官方 Field2d 输出，供 SimGUI 和调试面板读取。
    if (!registered) {
      TelemetryRegistry.registerBackend(
          "", new NetworkTablesTelemetryBackend(NetworkTableInstance.getDefault(), ""));
      registered = true;
    }
  }

  public void add(
      PhotonCamera device,
      Transform3d mount,
      SimCameraProperties properties,
      long seed,
      boolean streams,
      double range,
      ExposureCamera.Targets targets,
      DoublePredicate hidden,
      Consumer<Exposure> report) {
    var camera = new ExposureCamera(device, properties, field, targets, hidden, report);

    try {
      if (photon.getCameraSims().isEmpty()) {
        warmUp(camera);
      }

      properties.setRandomSeed(seed);
      camera.enableRawStream(streams);
      camera.enableProcessedStream(streams);
      camera.setMaxSightRange(range);
      photon.addCamera(camera, mount);
    } catch (RuntimeException | Error failure) {
      camera.close();
      throw failure;
    }
  }

  // 首次加载 OpenCV 放在启动期间。只计算预热帧，不发布，不消耗试验随机序列。
  private void warmUp(PhotonCameraSim camera) {
    var targets = new ArrayList<VisionTargetSim>();

    for (var tag : field.getTags()) {
      targets.add(new VisionTargetSim(tag.getPose(), TargetModel.kAprilTag36h11, tag.getID()));
    }

    if (targets.isEmpty()) {
      return;
    }

    camera.enableRawStream(false);
    camera.enableProcessedStream(false);
    var pose =
        targets
            .getFirst()
            .getPose()
            .transformBy(new Transform3d(3, 0, 0, new Rotation3d(0, 0, Math.PI)));
    camera.process(0, pose, new ArrayList<>(targets.subList(0, 1)));
    camera.process(0, pose, targets);
  }

  public void update(Pose3d body) {
    if (!photon.getCameraSims().isEmpty()) {
      photon.update(body);
    }
  }

  public Field2d debugField() {
    return photon.getDebugField();
  }

  @Override
  public void close() {
    for (var camera : photon.getCameraSims()) {
      camera.close();
    }

    photon.clearCameras();
  }
}
