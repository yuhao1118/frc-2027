// 在 PhotonVision 原生调度的曝光时刻决定单个镜头能否看见目标。
// 仍由官方相机生成像素、时间戳和空帧，发布和其他相机均不受修改。
package photonvision;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.function.DoublePredicate;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionTargetSim;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;

public final class ExposureCamera extends PhotonCameraSim {
  /** projectedAt 是 VisionSystemSim 查历史真值的时刻，reportedAt 是帧中上报的曝光时刻。 */
  public record Exposure(
      long sequence,
      double projectedAt,
      double reportedAt,
      double latencyMs,
      boolean hidden,
      int targets,
      Pose3d cameraPose) {}

  @FunctionalInterface
  public interface Targets {
    List<VisionTargetSim> at(double exposure, List<VisionTargetSim> tags);
  }

  private final Targets visible;
  private final DoublePredicate blocked;
  private final Consumer<Exposure> observe;
  private Optional<Long> next = Optional.empty();

  public ExposureCamera(
      PhotonCamera device,
      SimCameraProperties properties,
      Field field,
      Targets visible,
      DoublePredicate blocked,
      Consumer<Exposure> observe) {
    super(device, properties, field);
    this.visible = visible;
    this.blocked = blocked;
    this.observe = observe;
  }

  @Override
  public Optional<Long> consumeNextEntryTime() {
    next = super.consumeNextEntryTime();
    return next;
  }

  @Override
  public PhotonPipelineResult process(
      double latencyMs, Pose3d cameraPose, List<VisionTargetSim> targets) {
    // 直接调用 process 的预热不属于正式曝光。
    if (next.isEmpty()) {
      return super.process(latencyMs, cameraPose, targets);
    }

    double projectedAt = next.get() / 1e9 - latencyMs / 1000;
    next = Optional.empty();
    boolean hidden = blocked.test(projectedAt);

    if (hidden) {
      targets = new ArrayList<>();
    } else {
      targets = visible.at(projectedAt, targets);
    }

    var frame = super.process(latencyMs, cameraPose, targets);
    observe.accept(
        new Exposure(
            frame.metadata.sequenceID,
            projectedAt,
            frame.metadata.captureTimestampNanos / 1e9,
            latencyMs,
            hidden,
            frame.getTargets().size(),
            cameraPose));
    return frame;
  }
}
