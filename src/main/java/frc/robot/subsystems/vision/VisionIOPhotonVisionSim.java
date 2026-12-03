// 仿真视觉 IO：生产端从独立物理真值投影、按延迟经 NT 发布原始结果，
// 读取端与实车共用 VisionIOPhotonVision；标准 Field2d 叠加真值、相机、可见目标与估计。
package frc.robot.subsystems.vision;

import frc.robot.simulation.PhysicsWorld;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.smartdashboard.Field2d;

/**
 * 仿真视觉 IO：生产端曝光/延迟/NT 发布与场地图，读取端复用实车入口。生产与读取共用同名 PhotonCamera 句柄，使原始结果经 NT 往返；不提升实车
 * commissioning，不增加仿真专用解算入口。
 */
public final class VisionIOPhotonVisionSim implements VisionIO {
  private final VisionSimProducer producer;
  private final VisionIOGroup readers;
  private final DoubleSupplier clock;

  public VisionIOPhotonVisionSim(
      VisionConfig visionConfig,
      Field field,
      PhysicsWorld world,
      DoubleSupplier clock,
      DoubleFunction<Optional<Rotation2d>> heading,
      Supplier<Pose2d> estimatedPose,
      long seed) {
    this.clock = clock;
    var cameraSims = createCameraSims(visionConfig, field, seed);
    producer = new VisionSimProducer(cameraSims, field, world, clock, estimatedPose, seed);
    // 读取端与生产端共用同一 PhotonCamera，走 NT 读取加共用 Solver。
    var readerList = new ArrayList<VisionIO>();
    for (var c : cameraSims) {
      readerList.add(new VisionIOPhotonVision(c.photonCamera(), c.config(), field, heading));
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
              .setRandomSeed(seed + index);
      var sim = new PhotonCameraSim(photonCamera, properties, field);
      sim.enableRawStream(streams);
      sim.enableProcessedStream(streams);
      sim.setMaxSightRange(6);
      cameras.add(new CameraSim(index, config, photonCamera, sim));
      index++;
    }
    return cameras;
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    // 生产端先曝光、到期发布到 NT 并更新场地图；读取端随后从未消费帧解算。
    producer.step(clock.getAsDouble());
    readers.updateInputs(inputs);
    // 生产端丢帧（主动丢帧/队列溢出）与读取端裁剪分别诊断；读取端裁剪计入 inputs。
    Logger.recordOutput("Vision/Sim/ProducerDroppedFrames", producer.droppedFrames());
  }

  @Override
  public void close() {
    // 先关读取端 PhotonCamera 句柄，再关生产端 PhotonCameraSim 视频/OpenCV 资源；各关闭一次。
    readers.close();
    producer.close();
  }

  /** 供测试检查标准 Field2d 叠加对象（真值、相机、可见目标、估计）。 */
  Field2d simDebugField() {
    return producer.debugField();
  }

  /** 仿真相机：索引、配置、与读取端共用的 PhotonCamera，以及生产端投影用的 PhotonCameraSim。 */
  record CameraSim(
      int index, VisionConfig.Camera config, PhotonCamera photonCamera, PhotonCameraSim sim) {}
}
