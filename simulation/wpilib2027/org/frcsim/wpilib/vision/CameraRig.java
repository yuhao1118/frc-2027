// 使用官方相机系统按曝光历史投影。每台相机只发布帧，原设备句柄由读端持有。
// 多个 PhotonVision 镜头共用场地和机身历史。Limelight 在自己的管线中处理延迟。
package org.frcsim.wpilib.vision;

import com.google.gson.Gson;
import com.limelightvision.FieldMap;
import com.limelightvision.Limelight;
import com.limelightvision.PipelineConfiguration;
import com.limelightvision.sim.LimelightHardware;
import com.limelightvision.sim.LimelightSim;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;
import java.util.function.DoublePredicate;
import org.frcsim.wpilib.vision.ExposureCamera.Exposure;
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

public final class CameraRig implements AutoCloseable {
  private static boolean registered;
  private final Field field;
  private final VisionSystemSim photon = new VisionSystemSim("main");
  private final List<LimelightSim> lights = new ArrayList<>();

  public CameraRig(Field field) {
    this.field = field;
    photon.addAprilTags(field);
    // 仿真进程只注册一次官方 Field2d 输出，供 SimGUI 和调试面板读取。
    if (!registered) {
      TelemetryRegistry.registerBackend(
          "", new NetworkTablesTelemetryBackend(NetworkTableInstance.getDefault(), ""));
      registered = true;
    }
  }

  public void addPhoton(
      PhotonCamera device,
      Transform3d mount,
      SimCameraProperties properties,
      long seed,
      boolean streams,
      double range,
      DoublePredicate hidden,
      Consumer<Exposure> report) {
    var camera = new ExposureCamera(device, properties, field, hidden, report);
    try {
      if (photon.getCameraSims().isEmpty()) warmUp(camera);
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
    for (var tag : field.getTags())
      targets.add(new VisionTargetSim(tag.getPose(), TargetModel.kAprilTag36h11, tag.getID()));
    if (targets.isEmpty()) return;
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

  public void addLimelight(Limelight device, Transform3d mount, long seed) {
    var camera = new LimelightSim(device, LimelightHardware.LIMELIGHT_4);
    lights.add(camera);
    // 仿真管线显式发送角点。实车管线仍由设备端配置。
    var pipeline =
        PipelineConfiguration.fromString(
            """
        {"pipeline_type":"pipe_fiducial","send_corners":1}
        """);
    camera
        .withPipeline(0, pipeline)
        .withFieldMap(fieldMap(field))
        .withCameraPose(Pose3d.ZERO.transformBy(mount))
        .withSeed(seed);
  }

  public void update(Pose3d body) {
    if (!photon.getCameraSims().isEmpty()) photon.update(body);
    for (var light : lights) light.update(body);
  }

  public Field2d debugField() {
    return photon.getDebugField();
  }

  // 官方地图以场地中心为原点，标签变换是按行展开的 4×4 矩阵。
  public static FieldMap fieldMap(Field field) {
    record Fiducial(int id, double[] transform) {}
    record MapData(double fieldlength, double fieldwidth, List<Fiducial> fiducials) {}
    double length = field.getFieldLength();
    double width = field.getFieldWidth();
    var center = new Pose3d(length / 2, width / 2, 0, Rotation3d.ZERO);
    var tags = new ArrayList<Fiducial>();
    for (var tag : field.getTags()) {
      var pose = field.getTagPose(tag.getID()).orElseThrow().relativeTo(center);
      tags.add(new Fiducial(tag.getID(), pose.toMatrix().getData()));
    }
    return FieldMap.fromString(new Gson().toJson(new MapData(length, width, tags)));
  }

  @Override
  public void close() {
    for (var light : lights) light.close();
    lights.clear();
    for (var camera : photon.getCameraSims()) camera.close();
    photon.clearCameras();
  }
}
