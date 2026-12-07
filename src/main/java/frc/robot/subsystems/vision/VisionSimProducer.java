// 极薄官方 VisionSystemSim 适配：向 update(pose) 提供当前模型位姿即可。
// 官方系统负责历史、曝光、延迟、投影和 NT；标准 Field2d 由官方发布。
// 读取端复用实车 VisionIOPhotonVision + Solver。
package frc.robot.subsystems.vision;

import java.util.List;
import java.util.function.Supplier;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.TelemetryRegistry;

/** 官方 VisionSystemSim 适配：每周期向 update 提供当前模型位姿，由官方处理历史/曝光/延迟/投影/NT。 */
final class VisionSimProducer implements AutoCloseable {
  private final VisionSystemSim system;
  private final Supplier<Pose2d> modelPose;

  VisionSimProducer(
      List<VisionIOPhotonVisionSim.CameraSim> cameras, Field field, Supplier<Pose2d> modelPose) {
    this.modelPose = modelPose;
    system = new VisionSystemSim("main");
    // 标准 AprilTag 注册到官方系统。
    system.addAprilTags(field);
    for (var c : cameras) {
      system.addCamera(c.sim(), FrameObservation.cameraTransform(c.config()));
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
    system.update(modelPose.get());
  }

  @Override
  public void close() {
    for (var c : system.getCameraSims()) {
      c.close();
    }
  }
}
