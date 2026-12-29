// 在主线程验证相机帧、逐相机去重，并把合格观测交给底盘的位姿估计器。
// 真实、仿真和回放共用同一过滤流程及记录字段。
package frc.robot.subsystems.vision;

import frc.robot.field.FieldGeometry;
import frc.robot.lib.vision.AprilTagFrame;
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
  private static final double FUTURE_TOLERANCE_SECONDS = .005;
  private static final double MIN_SOLVE_HEIGHT_METERS = -.5;
  private static final double MAX_SOLVE_HEIGHT_METERS = 1;
  private static final double FIELD_MARGIN_METERS = .5;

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
    var frames = new ArrayList<>(List.of(inputs.measurements));
    frames.sort(
        Comparator.comparingDouble(AprilTagFrame::captureTime)
            .thenComparing(frame -> inputs.cameras[frame.cameraIndex()]));

    var accepted = new ArrayList<VisionObservation>(frames.size());
    var decisions = new String[frames.size()];

    for (int index = 0; index < frames.size(); index++) {
      var frame = frames.get(index);
      String camera = inputs.cameras[frame.cameraIndex()];
      String reason = rejection(frame, camera, now);

      if (reason.isEmpty()) {
        // Published 只表示通过相机侧筛选。曝光是否落在可用的里程计历史内，还要由底盘判断。
        accepted.add(VisionObservation.fromFrame(frame, camera));
        lastCapture.put(camera, frame.captureTime());
        lastAccepted = now;
        reason = "Published";
      }

      decisions[index] = camera + ":" + frame.sequence() + ":" + reason;
      Logger.recordOutput("Vision/" + camera + "/Decision", reason);
      Logger.recordOutput("Vision/" + camera + "/CaptureAgeSeconds", now - frame.captureTime());
      Logger.recordOutput("Vision/" + camera + "/ObservedPose", frame.solution().pose());
    }

    Logger.recordOutput("Vision/Decisions", decisions);
    return accepted;
  }

  private String rejection(AprilTagFrame frame, String camera, double now) {
    String reason = rejection(frame, field, now);

    if (!reason.isEmpty()) {
      return reason;
    }
    if (frame.captureTime() <= lastCapture.getOrDefault(camera, Double.NEGATIVE_INFINITY)) {
      return "DuplicateOrOutOfOrder";
    }

    return "";
  }

  /** 回放和现场共用物理边界。参与标签和解算能力已由每帧自身提供。 */
  static String rejection(AprilTagFrame frame, Field field, double now) {
    var solution = frame.solution();

    if (!Double.isFinite(frame.captureTime())
        || !Double.isFinite(frame.publishTime())
        || !Double.isFinite(frame.timeSyncAge())
        || !solution.isFinite()) {
      return "NonFinite";
    }
    if (frame.captureTime() > now + FUTURE_TOLERANCE_SECONDS
        || frame.publishTime() < frame.captureTime()) {
      return "TimestampOutOfRange";
    }

    switch (solution.status()) {
      case NO_SOLUTION -> {
        return "NoSolution";
      }
      case NO_TAGS -> {
        return "NoTags";
      }
      case WEAK_SINGLE_TAG -> {
        return "WeakSingleTag";
      }
      case INVALID_DATA -> {
        return "InvalidData";
      }
      case SOLVED -> {}
    }

    if (solution.tagCount() <= 0) {
      return "NoTags";
    }
    if (solution.distance() <= 0 || !solution.hasRequiredTags()) {
      return "InvalidData";
    }
    if (solution.z() < MIN_SOLVE_HEIGHT_METERS || solution.z() > MAX_SOLVE_HEIGHT_METERS) {
      return "NonPlanarPose";
    }
    if (!FieldGeometry.contains(field, solution.x(), solution.y(), FIELD_MARGIN_METERS)) {
      return "OutsideField";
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
