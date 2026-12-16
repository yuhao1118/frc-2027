// 在主线程验证相机帧、逐相机去重，并把合格观测交给底盘的位姿估计器。
// 真实、仿真和回放共用同一过滤流程及记录字段。
package frc.robot.subsystems.vision;

import frc.robot.subsystems.drive.Drive;
import java.util.*;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/** 主线程帧校验与逐相机去重，合格观测直接交给底盘的位姿估计器；真实/仿真/回放流程一致。 */
public final class Vision implements AutoCloseable {
  private final VisionIO io;
  private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();
  private final Field field;
  private final Drive drive;
  private final DoubleSupplier clock;
  private final Map<String, Double> lastCapture = new HashMap<>();
  private final Alert stale =
      new Alert(
          "Vision", "Cameras unavailable", "No fresh camera observations.", Alert.Level.MEDIUM);
  private double lastAccepted = Double.NEGATIVE_INFINITY;

  public Vision(VisionIO io, Field field, Drive drive) {
    this(io, field, drive, Timer::getTimestamp);
  }

  public Vision(VisionIO io, Field field, Drive drive, DoubleSupplier clock) {
    this.io = io;
    this.field = field;
    this.drive = drive;
    this.clock = clock;
  }

  public void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Vision/Frames", inputs);
    recordTagPoses();

    // 逐相机 Connected：用已记录输入展示真实连接状态，Published ≠ Connected ≠ Accepted。
    for (int i = 0; i < inputs.cameras.length; i++) {
      Logger.recordOutput("Vision/" + inputs.cameras[i] + "/Connected", inputs.connected[i]);
    }

    // 结构化观测直接来自 IO，无需解码；按曝光时刻跨相机排序，各相机独立去重后交给底盘。
    double now = clock.getAsDouble();
    var frames = new ArrayList<>(List.of(inputs.frames));
    frames.sort(
        Comparator.comparingDouble(FrameObservation::captureTime)
            .thenComparingInt(FrameObservation::cameraIndex));
    String[] decisions = new String[frames.size()];
    int i = 0;
    for (var f : frames) {
      String camera = inputs.cameras[f.cameraIndex()];
      String reason = f.rejection(field, now);
      if (reason.isEmpty()
          && f.captureTime() <= lastCapture.getOrDefault(camera, Double.NEGATIVE_INFINITY)) {
        reason = "DuplicateOrOutOfOrder";
      }
      if (reason.isEmpty()) {
        lastCapture.put(camera, f.captureTime());
        drive.addVisionObservation(
            new VisionObservation(
                f.pose(),
                f.captureTime(),
                f.xyStdDev(),
                f.yawStdDev(),
                f.independentHeading(),
                f.independentHeading() && f.tagCount() >= 2,
                camera));
        lastAccepted = now;
        reason = "Published";
      }
      decisions[i++] = camera + ":" + f.sequence() + ":" + reason;
      Logger.recordOutput("Vision/" + camera + "/Decision", reason);
      Logger.recordOutput("Vision/" + camera + "/CaptureAgeSeconds", now - f.captureTime());
      Logger.recordOutput("Vision/" + camera + "/ObservedPose", f.pose());
    }

    Logger.recordOutput("Vision/Decisions", decisions);
    stale.set(now - lastAccepted > .5);
    Logger.recordOutput("Vision/Healthy", now - lastAccepted <= .5);
  }

  /** 只读本周期已记录的连接状态，不把无可见标签当作断连。 */
  public List<String> disconnectedCameras() {
    var missing = new ArrayList<String>();
    for (int index = 0; index < inputs.cameras.length; index++) {
      if (!inputs.connected[index]) {
        missing.add(inputs.cameras[index]);
      }
    }
    return List.copyOf(missing);
  }

  private void recordTagPoses() {
    var targets = new ArrayList<List<Pose3d>>();
    for (int i = 0; i < inputs.cameras.length; i++) {
      targets.add(new ArrayList<>());
    }
    for (int i = 0; i < inputs.tagIds.length; i++) {
      targets.get(inputs.tagCameraIndices[i]).add(field.getTagPose(inputs.tagIds[i]).orElseThrow());
    }
    for (int i = 0; i < inputs.cameras.length; i++) {
      // 空数组同样逐周期输出，清除该相机上一帧的识别线。
      Logger.recordOutput(
          "Vision/" + inputs.cameras[i] + "/TagPoses", targets.get(i).toArray(Pose3d[]::new));
    }
  }

  @Override
  public void close() {
    stale.close();
    io.close();
  }
}
