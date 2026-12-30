// 有界读取 PhotonVision 未消费帧并交由共用解算器处理。
// 每台相机保留独立队列及连接状态，历史航向由定位提供；真实与仿真共用此读取入口。
package frc.robot.subsystems.vision.photon;

import frc.robot.field.FieldGeometry;
import frc.robot.lib.vision.RobotDetectionFrame;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.photon.PhotonFrameAdapter.CameraCalibration;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleFunction;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Rotation2d;

/** 排空全部未读帧，每个相机有显式队列上限；直产结构化观测，不经 Gson。 */
public final class VisionIOPhotonVision implements VisionIO {
  private final PhotonCamera camera;
  private final String logicalName;
  private final boolean detectsRobots;
  private final PhotonFrameAdapter adapter;
  private final Set<Integer> fieldTagIds;
  private int[] tagIds = new int[0];
  private int dropped;

  public VisionIOPhotonVision(
      Camera config, Field field, DoubleFunction<Optional<Rotation2d>> heading) {
    this(new PhotonCamera(config.deviceName()), config, field, heading);
  }

  public VisionIOPhotonVision(
      PhotonCamera camera,
      Camera config,
      Field field,
      DoubleFunction<Optional<Rotation2d>> heading) {
    this.camera = camera;

    // 实车和仿真统一使用配置的逻辑名。
    this.logicalName = config.name();
    detectsRobots = config.detection().isPresent();
    adapter = new PhotonFrameAdapter(config, field, heading, this::readCalibration);
    fieldTagIds = FieldGeometry.tagIds(field);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    var results = camera.getAllUnreadResults();
    boolean connected = camera.isConnected();

    int start = Math.max(0, results.size() - 32);
    dropped += start;
    if (detectsRobots) {
      inputs.setCamera(logicalName, connected, new int[0], dropped, new CameraFrame[0]);
      inputs.robotDetections = robotFrames(results.subList(start, results.size()));
      return;
    }

    updateVisibleTags(connected, results);
    var frames = adaptFrames(results, start);
    inputs.setCamera(logicalName, connected, tagIds, dropped, frames);
  }

  private void updateVisibleTags(boolean connected, List<PhotonPipelineResult> results) {
    if (!connected) {
      tagIds = new int[0];
    } else if (!results.isEmpty()) {
      // 显示只取最新检测帧；合法 ID 在读取边界筛选，不依赖定位解算是否接受。
      tagIds =
          results.getLast().getTargets().stream()
              .mapToInt(target -> target.getFiducialId())
              .filter(fieldTagIds::contains)
              .distinct()
              .sorted()
              .toArray();
    }
  }

  // 截断按曝光计数，同一曝光的多个目标不会被拆开。
  static RobotDetectionFrame[] robotFrames(List<PhotonPipelineResult> results) {
    var frames = new ArrayList<RobotDetectionFrame>();
    for (var result : results) {
      var meta = result.metadata;
      double capture = result.getTimestampSeconds();
      double publish = meta.publishTimestampNanos / 1e9;
      double sync = meta.timeSinceLastPong / 1e9;
      int before = frames.size();
      for (var target : result.getTargets()) {
        if (target.getFiducialId() < 0 && target.getDetectedObjectClassID() >= 0) {
          frames.add(
              new RobotDetectionFrame(
                  0,
                  meta.sequenceID,
                  capture,
                  publish,
                  sync,
                  target.getDetectedObjectClassID(),
                  target.getDetectedObjectConfidence(),
                  target.getYaw(),
                  target.getPitch()));
        }
      }
      if (frames.size() == before) {
        frames.add(
            new RobotDetectionFrame(0, meta.sequenceID, capture, publish, sync, -1, 0, 0, 0));
      }
    }
    return frames.toArray(RobotDetectionFrame[]::new);
  }

  private CameraFrame[] adaptFrames(List<PhotonPipelineResult> results, int start) {
    var frames = new CameraFrame[results.size() - start];

    for (int i = start; i < results.size(); i++) {
      frames[i - start] = adapter.toFrame(results.get(i));
    }

    return frames;
  }

  // NT 还没发布完整内参时，解算器跳过地面约束，继续尝试其他方法。
  private Optional<CameraCalibration> readCalibration() {
    var matrix = camera.getCameraMatrix();
    var distortion = camera.getDistCoeffs();

    if (matrix.isEmpty() || distortion.isEmpty()) {
      return Optional.empty();
    }

    return Optional.of(new CameraCalibration(matrix.get(), distortion.get()));
  }

  @Override
  public void close() {
    camera.close();
  }
}
