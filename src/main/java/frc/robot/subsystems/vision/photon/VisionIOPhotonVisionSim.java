// 仿真视觉 IO：生产端向官方 VisionSystemSim.update 提供当前模型位姿，
// 读取端与实车共用 VisionIOPhotonVision；标准 Field2d 显示模型位姿、相机与可见目标。
package frc.robot.subsystems.vision.photon;

import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOGroup;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.IntSupplier;
import java.util.function.Supplier;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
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
      Supplier<Pose2d> modelPose,
      IntSupplier placements,
      DoubleFunction<Optional<Rotation2d>> heading,
      long seed) {
    var cameraSims = createCameraSims(visionConfig, field, seed);
    producer = new PhotonSimProducer(cameraSims, field, modelPose, placements);
    // 读取端与生产端共用同一 PhotonCamera，走 NT 读取加共用 PhotonFrameAdapter。
    var readerList = new ArrayList<VisionIO>();
    for (var c : cameraSims) {
      readerList.add(
          new VisionIOPhotonVision(
              c.photonCamera(), c.config(), field, heading, producer::discardingFrames));
    }
    readers = new VisionIOGroup(readerList);
  }

  // 每台模拟相机使用固定但独立的随机种子；NT 名称带机器人代号前缀隔离订阅生命周期。
  // 视频流默认开启以便在 AdvantageScope Camera Streams 查看画面与标签检测叠加；
  // 性能敏感时用 -Dfrc.sim.vision.streams=false 关闭。
  private static List<CameraSim> createCameraSims(
      VisionConfig visionConfig, Field field, long seed) {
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
              .setLatencyStdDevMs(0)
              .setRandomSeed(seed + index);
      var sim = new PhotonCameraSim(photonCamera, properties, field);
      sim.enableRawStream(streams);
      sim.enableProcessedStream(streams);
      sim.setMaxSightRange(6);
      cameras.add(new CameraSim(config, photonCamera, sim));
      index++;
    }
    return cameras;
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

  /** 仿真相机：配置、与读取端共用的 PhotonCamera，以及生产端投影用的 PhotonCameraSim。 */
  record CameraSim(VisionConfig.Camera config, PhotonCamera photonCamera, PhotonCameraSim sim) {}
}
