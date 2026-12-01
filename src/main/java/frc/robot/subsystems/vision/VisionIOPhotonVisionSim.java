// 从独立物理真实位姿投影标签，并模拟曝光时刻及延迟交付队列。
// 使用 PhotonVision 共用解算器，传感器生成不读取定位估计。
package frc.robot.subsystems.vision;

import frc.robot.simulation.PhysicsWorld;
import java.util.*;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;
import org.photonvision.PhotonCamera;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.*;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.*;

/** 确定性的曝光/延迟队列；PhotonVision 从独立真实位姿投影标签。 */
public final class VisionIOPhotonVisionSim implements VisionIO {
  private record CameraSim(
      int index,
      VisionConfig.Camera config,
      PhotonCamera camera,
      PhotonCameraSim sim,
      FrameObservation.Solver solver) {}

  private record Pending(
      double delivery,
      CameraSim camera,
      PhotonPipelineResult result,
      boolean outlier,
      double outlierMeters) {}

  private final List<CameraSim> cameras = new ArrayList<>();
  private final List<VisionTargetSim> tags = new ArrayList<>();
  private final PriorityQueue<Pending> pending =
      new PriorityQueue<>(Comparator.comparingDouble(Pending::delivery));
  private final PhysicsWorld world;
  private final DoubleSupplier clock;
  private final Random random;
  private double nextCapture;
  private boolean captureStarted;
  private long sequence;
  private int dropped;

  public VisionIOPhotonVisionSim(
      VisionConfig visionConfig,
      Field field,
      PhysicsWorld world,
      DoubleSupplier clock,
      DoubleFunction<Optional<Rotation2d>> heading,
      long seed) {
    this.world = world;
    this.clock = clock;
    random = new Random(seed);

    // 场地标签从独立布局建立，每台模拟相机使用固定但独立的随机种子。
    for (var tag : field.getTags()) {
      tags.add(new VisionTargetSim(tag.getPose(), TargetModel.kAprilTag36h11, tag.getID()));
    }

    int index = 0;
    for (var config : visionConfig.cameras()) {
      var camera = new PhotonCamera("sim-" + visionConfig.id() + "-" + config.name());
      var properties =
          new SimCameraProperties()
              .setCalibration(960, 720, Rotation2d.fromDegrees(100))
              .setCalibError(.08, .04)
              .setFPS(30)
              .setRandomSeed(seed + index);
      var sim = new PhotonCameraSim(camera, properties, field);
      sim.enableRawStream(false);
      sim.enableProcessedStream(false);
      sim.setMaxSightRange(6);
      cameras.add(
          new CameraSim(
              index, config, camera, sim, new FrameObservation.Solver(config, field, heading)));
      index++;
    }
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    double now = clock.getAsDouble();
    if (!captureStarted) {
      nextCapture = world.time();
      captureStarted = true;
    }
    captureAvailable();
    inputs.frames = deliverFrames(now);
    inputs.cameras = cameras.stream().map(c -> c.config().name()).toArray(String[]::new);
    inputs.connected = new boolean[cameras.size()];
    Arrays.fill(inputs.connected, true);
    inputs.droppedFrames = dropped;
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
      var p = new Pose3d(truth).plus(FrameObservation.cameraTransform(c.config()));
      var result = c.sim().process(faults.visionLatencySeconds() * 1000, p, tags);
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
          new Pending(
              nextCapture + faults.visionLatencySeconds(),
              c,
              result,
              random.nextDouble() < faults.visionOutlierProbability(),
              faults.visionOutlierMeters()));
    }
  }

  private FrameObservation[] deliverFrames(double now) {
    var frames = new ArrayList<FrameObservation>();
    while (!pending.isEmpty() && pending.peek().delivery() <= now) {
      var item = pending.remove();
      // 真实 PhotonVision 在交付时用曝光时刻的航向历史解算；
      // 仿真若在曝光时解算，会向定位要未来的陀螺样本。
      var frame =
          item.camera().solver().solve(item.result()).withCameraIndex(item.camera().index());
      if (item.outlier()) {
        frame = withOutlier(frame, item.outlierMeters());
      }
      frames.add(frame);
    }
    return frames.toArray(FrameObservation[]::new);
  }

  private static FrameObservation withOutlier(FrameObservation frame, double meters) {
    return new FrameObservation(
        frame.cameraIndex(),
        frame.sequence(),
        frame.captureTime(),
        frame.publishTime(),
        frame.timeSyncAge(),
        frame.x() + meters,
        frame.y(),
        frame.z(),
        frame.roll(),
        frame.pitch(),
        frame.yaw(),
        frame.tagCount(),
        frame.distance(),
        frame.ambiguity(),
        frame.independentHeading(),
        frame.solve());
  }

  @Override
  public void close() {
    for (var c : cameras) {
      c.sim().close();
      c.camera().close();
    }
  }
}
