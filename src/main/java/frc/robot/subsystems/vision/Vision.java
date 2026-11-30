// 在主线程验证相机帧、逐相机去重并交付定位观测。
// 真实、仿真和回放共用同一过滤流程及记录字段。
package frc.robot.subsystems.vision;

import frc.robot.localization.VisionObservation;
import java.util.*;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/** 主线程帧校验与逐相机去重，真实/仿真/回放流程一致。 */
public final class Vision extends SubsystemBase implements AutoCloseable {
  private final VisionIO io;
  private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();
  private final Optional<VisionField> field;
  private final Consumer<VisionObservation> consumer;
  private final DoubleSupplier clock;
  private final Map<String, Double> lastCapture = new HashMap<>();
  private final Alert stale =
      new Alert(
          "Vision",
          "Cameras unavailable",
          "No fresh synchronized camera observations.",
          Alert.Level.MEDIUM);
  private final Alert configuration =
      new Alert(
          "Vision",
          "Vision not commissioned",
          "Configure camera extrinsics and matching field layout.",
          Alert.Level.MEDIUM);
  private double lastAccepted = Double.NEGATIVE_INFINITY;
  private long lastLegacy;

  public Vision(VisionIO io, Optional<VisionField> field, Consumer<VisionObservation> consumer) {
    this(io, field, consumer, Timer::getTimestamp);
  }

  public Vision(
      VisionIO io,
      Optional<VisionField> field,
      Consumer<VisionObservation> consumer,
      DoubleSupplier clock) {
    this.io = io;
    this.field = field;
    this.consumer = consumer;
    this.clock = clock;
    configuration.set(field.isEmpty());
  }

  public void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Vision/Frames", inputs);

    // 先解码完整记录帧，旧版单载荷在边界转换成同一帧契约。
    double now = clock.getAsDouble();
    var frames = new ArrayList<CameraFrame>();
    for (String json : inputs.frames) {
      try {
        frames.add(CameraFrame.fromJson(json));
      } catch (IllegalArgumentException e) {
        Logger.recordOutput("Vision/MalformedFrame", e.toString());
      }
    }
    if (inputs.frameTimestampNs > 0 && inputs.frameTimestampNs != lastLegacy) {
      lastLegacy = inputs.frameTimestampNs;
      LimelightFrame.parse(lastLegacy, inputs.botpose)
          .ifPresent(f -> frames.add(CameraFrame.limelight("legacy", lastLegacy, f)));
    }

    // 跨相机按曝光时刻排序，各相机独立去重后再发布定位观测。
    frames.sort(
        Comparator.comparingDouble(CameraFrame::captureTime).thenComparing(CameraFrame::camera));
    String[] decisions = new String[frames.size()];
    int i = 0;
    for (var f : frames) {
      String reason = frameRejection(f, now);
      if (reason.isEmpty()
          && f.captureTime() <= lastCapture.getOrDefault(f.camera(), Double.NEGATIVE_INFINITY)) {
        reason = "DuplicateOrOutOfOrder";
      }
      if (reason.isEmpty()) {
        lastCapture.put(f.camera(), f.captureTime());
        consumer.accept(
            new VisionObservation(
                f.pose(),
                f.captureTime(),
                f.xyStdDev(),
                f.yawStdDev(),
                f.independentHeading(),
                f.independentHeading()
                    && f.tagIds().length >= 2
                    && f.distance() < 3
                    && f.ambiguity() < .2,
                f.camera()));
        lastAccepted = now;
        reason = "Published";
      }
      decisions[i++] = f.camera() + ":" + f.sequence() + ":" + reason;
      Logger.recordOutput("Vision/" + f.camera() + "/Decision", reason);
      Logger.recordOutput("Vision/" + f.camera() + "/CaptureAgeSeconds", now - f.captureTime());
      Logger.recordOutput("Vision/" + f.camera() + "/ObservedPose", f.pose());
    }

    Logger.recordOutput("Vision/Decisions", decisions);
    stale.set(field.isPresent() && now - lastAccepted > .5);
    Logger.recordOutput("Vision/Healthy", now - lastAccepted <= .5);
  }

  private String frameRejection(CameraFrame frame, double now) {
    if (field.isEmpty()) {
      return "NotConfigured";
    }
    return frame.rejection(field.get(), now);
  }

  @Override
  public void close() {
    CommandScheduler.getInstance().unregisterSubsystem(this);
    stale.close();
    configuration.close();
    io.close();
  }
}
