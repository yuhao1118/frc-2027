// 在主线程验证相机帧、逐相机去重，并把合格观测交给底盘的位姿估计器。
// 真实、仿真和回放共用同一过滤流程及记录字段。
package frc.robot.subsystems.vision;

import frc.robot.subsystems.drive.Drive;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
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
    recordConnections();

    double now = clock.getAsDouble();
    var observations = filterFrames(now);
    publishByCaptureTime(observations);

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

  /** 同一曝光按逻辑名稳定排序，改变相机配置的排列不会改变融合顺序。 */
  private List<VisionObservation> filterFrames(double now) {
    var frames = new ArrayList<>(List.of(inputs.frames));
    frames.sort(
        Comparator.comparingDouble(FrameObservation::captureTime)
            .thenComparing(frame -> inputs.cameras[frame.cameraIndex()]));

    var accepted = new ArrayList<VisionObservation>(frames.size());
    var decisions = new String[frames.size()];
    for (int index = 0; index < frames.size(); index++) {
      var frame = frames.get(index);
      String camera = inputs.cameras[frame.cameraIndex()];
      String reason = rejection(frame, camera, now);
      if (reason.isEmpty()) {
        accepted.add(frame.toObservation(camera));
        lastCapture.put(camera, frame.captureTime());
        lastAccepted = now;
        reason = "Published";
      }
      decisions[index] = camera + ":" + frame.sequence() + ":" + reason;
      Logger.recordOutput("Vision/" + camera + "/Decision", reason);
      Logger.recordOutput("Vision/" + camera + "/CaptureAgeSeconds", now - frame.captureTime());
      Logger.recordOutput("Vision/" + camera + "/ObservedPose", frame.pose());
    }
    Logger.recordOutput("Vision/Decisions", decisions);
    return accepted;
  }

  private String rejection(FrameObservation frame, String camera, double now) {
    String reason = frame.rejection(field, now);
    if (!reason.isEmpty()) {
      return reason;
    }
    if (frame.captureTime() <= lastCapture.getOrDefault(camera, Double.NEGATIVE_INFINITY)) {
      return "DuplicateOrOutOfOrder";
    }
    return "";
  }

  /** 只合并本批曝光时刻完全相同的观测，不等待下一周期的相机。 */
  private void publishByCaptureTime(List<VisionObservation> observations) {
    int start = 0;
    while (start < observations.size()) {
      double time = observations.get(start).timestampSeconds();
      int end = start + 1;
      while (end < observations.size() && observations.get(end).timestampSeconds() == time) {
        end++;
      }
      drive.addVisionObservation(observations.subList(start, end));
      start = end;
    }
  }

  private void recordConnections() {
    for (int i = 0; i < inputs.cameras.length; i++) {
      Logger.recordOutput("Vision/" + inputs.cameras[i] + "/Connected", inputs.connected[i]);
    }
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
