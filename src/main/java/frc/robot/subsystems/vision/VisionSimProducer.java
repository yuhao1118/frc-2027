// 仿真视觉生产端：从独立物理真值曝光、按延迟队列经 NT 发布原始 PhotonPipelineResult，
// 并维护 PhotonVision 标准 Field2d（真值、相机、可见目标、估计叠加）。不参与解算或融合。
package frc.robot.subsystems.vision;

import frc.robot.simulation.PhysicsWorld;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.PriorityQueue;
import java.util.Random;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.simulation.VisionTargetSim;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.TelemetryRegistry;

/**
 * 仿真生产端：曝光、延迟交付、NT 发布与标准场地图；真值来自 PhysicsWorld，不读估计用于生产。 估计仅用于地图叠加。NT 后端按进程注册一次，使 Telemetry.log 发布的
 * Sim Field 在仪表盘可见。
 */
final class VisionSimProducer implements AutoCloseable {
  private final List<VisionIOPhotonVisionSim.CameraSim> cameras;
  private final List<VisionTargetSim> tags = new ArrayList<>();
  private final PriorityQueue<Pending> pending =
      new PriorityQueue<>(Comparator.comparingDouble(Pending::delivery));
  private final VisionSystemSim system;
  private final Field2d debugField;
  private final PhysicsWorld world;
  private final DoubleSupplier clock;
  private final Supplier<Pose2d> estimatedPose;
  private final Random random;
  private double nextCapture;
  private boolean captureStarted;
  private long sequence;
  private int dropped;
  private final List<Pose2d> visibleTargets = new ArrayList<>();
  private static final Transform3d EMPTY_TRANSFORM = new Transform3d();

  VisionSimProducer(
      List<VisionIOPhotonVisionSim.CameraSim> cameras,
      Field field,
      PhysicsWorld world,
      DoubleSupplier clock,
      Supplier<Pose2d> estimatedPose,
      long seed) {
    this.cameras = cameras;
    this.world = world;
    this.clock = clock;
    this.estimatedPose = estimatedPose;
    random = new Random(seed);
    system = new VisionSystemSim("main");
    debugField = system.getDebugField();
    // 标准场地图注册标签；apriltag 对象由 update(null) 从 targetSets 刷新。
    system.addAprilTags(field);
    for (var tag : field.getTags()) {
      tags.add(new VisionTargetSim(tag.getPose(), TargetModel.kAprilTag36h11, tag.getID()));
    }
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

  int droppedFrames() {
    return dropped;
  }

  Field2d debugField() {
    return debugField;
  }

  void step(double now) {
    if (!captureStarted) {
      nextCapture = world.time();
      captureStarted = true;
    }
    captureAvailable();
    var delivered = deliver(now);
    updateFieldMap(delivered);
  }

  private void captureAvailable() {
    int batches = 0;
    // 曝光不能超过已有的真实位姿，不足时留到下一周期。
    while (nextCapture <= world.time() && batches++ < 8) {
      var truth = world.samplePose(nextCapture);
      if (truth.isPresent()) {
        sequence++;
        captureCameras(truth.get());
      }
      nextCapture += 1.0 / 30;
    }
  }

  private void captureCameras(Pose2d truth) {
    var faults = world.faults();
    for (var c : cameras) {
      if (random.nextDouble() < faults.visionDropProbability()) {
        dropped++;
        continue;
      }
      // 离群故障迁移到传感器生成侧：对投影用的相机位置施加场地 X 偏移，PhysicsWorld 真值不变。
      boolean outlier = random.nextDouble() < faults.visionOutlierProbability();
      var captureTruth =
          outlier
              ? new Pose2d(
                  truth.getX() + faults.visionOutlierMeters(), truth.getY(), truth.getRotation())
              : truth;
      var cameraPose = new Pose3d(captureTruth).plus(FrameObservation.cameraTransform(c.config()));
      var result = c.sim().process(faults.visionLatencySeconds() * 1000, cameraPose, tags);
      result.metadata.captureTimestampNanos = Math.round(nextCapture * 1e9);
      result.metadata.publishTimestampNanos =
          Math.round((nextCapture + faults.visionLatencySeconds()) * 1e9);
      result.metadata.sequenceID = sequence;
      result.metadata.timeSinceLastPong = 0;
      if (pending.size() >= 256) {
        pending.poll();
        dropped++;
      }
      pending.add(
          new Pending(nextCapture + faults.visionLatencySeconds(), c, result, captureTruth));
    }
  }

  private List<Delivered> deliver(double now) {
    var delivered = new ArrayList<Delivered>();
    while (!pending.isEmpty() && pending.peek().delivery() <= now) {
      var item = pending.remove();
      // receiveTimestamp 取发布时刻（ns）；result 内曝光/发布元数据由生产端保留，读取端不改写。
      item.camera().sim().submitProcessedFrame(item.result(), Math.round(item.delivery() * 1e9));
      delivered.add(new Delivered(item.camera(), item.result(), item.captureTruth()));
    }
    return delivered;
  }

  private void updateFieldMap(List<Delivered> delivered) {
    // 机器人、相机安装位置与估计显示当前时刻；可见目标对应最近交付的曝光帧。
    var truth = world.pose();
    debugField.setRobotPose(truth);
    var cameraPoses = new ArrayList<Pose2d>();
    for (var c : cameras) {
      cameraPoses.add(
          new Pose3d(truth).plus(FrameObservation.cameraTransform(c.config())).toPose2d());
    }
    debugField.getObject("cameras").setPoses(cameraPoses);
    debugField.getObject("estimatedRobot").setPose(estimatedPose.get());
    // 有交付才刷新可见目标；交付但无目标时清空，无交付时保留上一次。
    if (!delivered.isEmpty()) {
      visibleTargets.clear();
      for (var d : delivered) {
        var cameraPose =
            new Pose3d(d.captureTruth())
                .plus(FrameObservation.cameraTransform(d.camera().config()));
        for (var target : d.result().getTargets()) {
          var trf = target.getBestCameraToTarget();
          if (trf.equals(EMPTY_TRANSFORM)) {
            continue;
          }
          visibleTargets.add(cameraPose.transformBy(trf).toPose2d());
        }
      }
    }
    debugField.getObject("visibleTargetPoses").setPoses(visibleTargets);
    // 空值分支刷新 apriltag 对象并经 Telemetry 发布；不触发非空分支的自动相机帧生成。
    system.update((Pose3d) null);
  }

  @Override
  public void close() {
    for (var c : cameras) {
      c.sim().close();
    }
  }

  private record Pending(
      double delivery,
      VisionIOPhotonVisionSim.CameraSim camera,
      PhotonPipelineResult result,
      Pose2d captureTruth) {}

  private record Delivered(
      VisionIOPhotonVisionSim.CameraSim camera, PhotonPipelineResult result, Pose2d captureTruth) {}
}
