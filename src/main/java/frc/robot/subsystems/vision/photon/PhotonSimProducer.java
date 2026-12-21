// 极薄官方 VisionSystemSim 适配：向 update(pose) 提供当前模型位姿即可。
// 官方系统负责历史、曝光、延迟、投影和 NT；标准 Field2d 由官方发布。
// 读取端复用实车 VisionIOPhotonVision + PhotonFrameAdapter。模型被搬动后丢弃按旧位置渲染的在途帧。
package frc.robot.subsystems.vision.photon;

import java.util.List;
import java.util.function.IntSupplier;
import java.util.function.Supplier;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.TelemetryRegistry;

/** 官方 VisionSystemSim 适配：每周期向 update 提供当前模型位姿，由官方处理历史/曝光/延迟/投影/NT。 */
final class PhotonSimProducer implements AutoCloseable {
  private final VisionSystemSim system;
  private final List<VisionIOPhotonVisionSim.CameraSim> cameras;
  private final Supplier<Pose2d> modelPose;
  private final IntSupplier placements;
  private int lastPlacement;
  private boolean discardingFrames;
  private double discardUntil = Double.NEGATIVE_INFINITY;

  PhotonSimProducer(
      List<VisionIOPhotonVisionSim.CameraSim> cameras,
      Field field,
      Supplier<Pose2d> modelPose,
      IntSupplier placements) {
    this.cameras = cameras;
    this.modelPose = modelPose;
    this.placements = placements;
    lastPlacement = placements.getAsInt();
    system = new VisionSystemSim("main");
    // 标准 AprilTag 注册到官方系统。
    system.addAprilTags(field);
    for (var c : cameras) {
      system.addCamera(c.sim(), c.config().robotToCamera());
    }
    registerNetworkTablesBackend();
  }

  /** Telemetry 默认后端丢弃数据；按进程注册一次 NT 后端，使 Sim Field 发布到仪表盘。 */
  private static volatile boolean ntBackendRegistered = false;

  private static void registerNetworkTablesBackend() {
    if (ntBackendRegistered) {
      return;
    }
    TelemetryRegistry.registerBackend(
        "", new NetworkTablesTelemetryBackend(NetworkTableInstance.getDefault(), ""));
    ntBackendRegistered = true;
  }

  Field2d debugField() {
    return system.getDebugField();
  }

  /** 每周期向官方系统提供当前模型位姿；曝光/延迟/投影/NT 全由官方处理。 */
  void step() {
    if (placements.getAsInt() != lastPlacement) {
      // 模型刚被搬到新位置：按旧位置渲染的帧还在延迟队列里，到齐之前不交付，
      // 相当于摆放之后视觉重新出图。
      lastPlacement = placements.getAsInt();
      discardUntil = Timer.getMonotonicTimestamp() + inFlightSeconds();
    }
    system.update(modelPose.get());
    discardingFrames = Timer.getMonotonicTimestamp() < discardUntil;
  }

  boolean discardingFrames() {
    return discardingFrames;
  }

  // 在途帧最晚的到达时间：帧周期加平均延迟。
  private double inFlightSeconds() {
    double seconds = 0;
    for (var camera : cameras) {
      var properties = camera.sim().prop;
      seconds = Math.max(seconds, 1.0 / properties.getFPS() + properties.getAvgLatencyMs() / 1000);
    }
    return seconds;
  }

  @Override
  public void close() {
    for (var c : system.getCameraSims()) {
      c.close();
    }
  }
}
