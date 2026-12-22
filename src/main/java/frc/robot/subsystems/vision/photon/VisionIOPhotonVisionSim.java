// 仿真视觉 IO：生产端向官方 VisionSystemSim.update 提供当前模型位姿，
// 读取端与实车共用 VisionIOPhotonVision；标准 Field2d 显示模型位姿、相机与可见目标。
package frc.robot.subsystems.vision.photon;

import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOGroup;
import frc.robot.subsystems.vision.photon.PhotonFrameAdapter.CameraCalibration;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.IntSupplier;
import java.util.function.Supplier;
import org.photonvision.PhotonCamera;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionTargetSim;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.smartdashboard.Field2d;

/**
 * 仿真视觉 IO：生产端向官方 VisionSystemSim 提供模型位姿，读取端复用实车入口。生产与读取共用同名 PhotonCamera 句柄，使原始结果经 NT
 * 往返；所有配置相机默认接入，不增加仿真专用解算入口。
 */
public final class VisionIOPhotonVisionSim implements VisionIO {
  private final PhotonSimProducer producer;
  private final VisionIOGroup readers;

  public VisionIOPhotonVisionSim(
      VisionConfig visionConfig,
      Field field,
      Supplier<Pose3d> modelPose,
      IntSupplier placements,
      DoubleFunction<Optional<Rotation2d>> heading,
      long seed) {
    this(visionConfig, field, modelPose, placements, heading, seed, STANDARD);
  }

  public VisionIOPhotonVisionSim(
      VisionConfig visionConfig,
      Field field,
      Supplier<Pose3d> modelPose,
      IntSupplier placements,
      DoubleFunction<Optional<Rotation2d>> heading,
      long seed,
      Factory factory) {
    var cameraSims = createCameraSims(visionConfig, field, seed, factory);
    producer = new PhotonSimProducer(cameraSims, field, modelPose, placements);
    // 读取端与生产端共用同一 PhotonCamera，走 NT 读取加共用 PhotonFrameAdapter。
    var readerList = new ArrayList<VisionIO>();
    for (var c : cameraSims) {
      readerList.add(
          new VisionIOPhotonVision(
              c.sim().getCamera(), c.config(), field, heading, producer::discardingFrames));
    }
    readers = new VisionIOGroup(readerList);
  }

  // 每台模拟相机使用固定但独立的随机种子；NT 名称带机器人代号前缀隔离订阅生命周期。
  // 视频流默认开启以便在 AdvantageScope Camera Streams 查看画面与标签检测叠加；
  // 性能敏感时用 -Dfrc.sim.vision.streams=false 关闭。
  private static List<CameraSim> createCameraSims(
      VisionConfig visionConfig, Field field, long seed, Factory factory) {
    boolean streams = Boolean.parseBoolean(System.getProperty("frc.sim.vision.streams", "true"));
    var cameras = new ArrayList<CameraSim>();
    int index = 0;
    for (var config : visionConfig.cameras()) {
      var photonCamera = new PhotonCamera("sim-" + visionConfig.id() + "-" + config.name());
      var properties =
          new SimCameraProperties()
              .setCalibration(960, 720, Rotation2d.fromDegrees(100))
              .setCalibError(.08, .04)
              .setFPS(30)
              .setAvgLatencyMs(60)
              .setLatencyStdDevMs(0);
      var installed = factory.create(config, photonCamera, properties, field);
      var sim = installed.sim();
      if (index == 0) warmUp(sim, config, field);
      properties.setRandomSeed(seed + index);
      sim.enableRawStream(streams);
      sim.enableProcessedStream(streams);
      sim.setMaxSightRange(6);
      cameras.add(installed);
      index++;
    }
    return cameras;
  }

  // 车静止在看不到标签的位置时，OpenCV 首次装载可能落在第一脚加速中间。
  // 用独立的解算器预热单标和多标路径，丢弃结果。不提交帧、不发视频，之后才为各镜头设种子。
  private static void warmUp(PhotonCameraSim camera, Camera config, Field field) {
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
    var calibration =
        new CameraCalibration(camera.prop.getIntrinsics(), camera.prop.getDistCoeffs());
    var isolated =
        new PhotonFrameAdapter(
            config, field, time -> Optional.of(Rotation2d.ZERO), () -> Optional.of(calibration));
    isolated.toFrame(camera.process(0, pose, new ArrayList<>(targets.subList(0, 1))));
    isolated.toFrame(camera.process(0, pose, targets));
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    // 生产端向官方系统提供当前模型位姿；读取端随后从未消费帧解算。
    producer.step();
    readers.updateInputs(inputs);
  }

  @Override
  public void close() {
    // 先关读取端 PhotonCamera 句柄，再关生产端 PhotonCameraSim 视频/OpenCV 资源；各关闭一次。
    readers.close();
    producer.close();
  }

  /** 供测试检查标准 Field2d 对象（模型位姿、相机、可见目标）。 */
  Field2d simDebugField() {
    return producer.debugField();
  }

  /** 投影使用实装位姿 actual，读取仍按 config 的标定求解。 */
  public record CameraSim(Camera config, Transform3d actual, PhotonCameraSim sim) {}

  @FunctionalInterface
  public interface Factory {
    CameraSim create(
        Camera config, PhotonCamera device, SimCameraProperties properties, Field field);
  }

  public static final Factory STANDARD =
      (config, device, properties, field) ->
          new CameraSim(
              config, config.robotToCamera(), new PhotonCameraSim(device, properties, field));
}
