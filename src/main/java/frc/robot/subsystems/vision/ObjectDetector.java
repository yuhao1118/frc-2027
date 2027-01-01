// 每个物体镜头独立按曝光时间去重、投影并发布同帧的全部场地中心。
// 保险杠只保留有效曝光，其他镜头的新空帧立即撤销旧观测。
package frc.robot.subsystems.vision;

import frc.robot.field.FieldGeometry;
import frc.robot.lib.vision.ObjectObservation;
import frc.robot.lib.vision.RobotDetectionFrame;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.vision.VisionAssembly.ObjectCameraInputs;
import frc.robot.subsystems.vision.VisionConfig.Target;
import frc.robot.subsystems.vision.VisionIO.VisionIOInputs;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.function.Consumer;
import org.photonvision.PhotonUtils;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;

final class ObjectDetector {
  private static final double MAX_AGE_SECONDS = .15;

  private static final ObjectObservation EMPTY = new ObjectObservation(Double.NaN, List.of());

  private final Field field;
  private final PoseState poseState;
  private final ObjectCameraInputs camera;
  private final Target target;
  private final Consumer<ObjectObservation> publish;
  private ObjectObservation latest = EMPTY;
  // 失效清空结果时仍保留已处理时刻，避免重连后重复帧复活。
  private double lastCapture = Double.NEGATIVE_INFINITY;

  ObjectDetector(
      Field field,
      PoseState poseState,
      ObjectCameraInputs camera,
      Target target,
      Consumer<ObjectObservation> publish) {
    this.field = field;
    this.poseState = poseState;
    this.camera = camera;
    this.target = target;
    this.publish = publish;
  }

  void update(VisionIOInputs inputs, double now) {
    int index = Arrays.asList(inputs.cameras).indexOf(camera.name);
    if (index < 0 || !inputs.connected[index] || !poseState.precise()) {
      latest = EMPTY;
    } else {
      latest = observe(inputs, index, now);
    }
    publish.accept(latest);
  }

  private ObjectObservation observe(VisionIOInputs inputs, int index, double now) {
    var centers = new ArrayList<Pose3d>();
    double newest = Double.NEGATIVE_INFINITY;
    for (var frame : inputs.robotDetections) {
      double time = frame.captureTime();
      if (frame.cameraIndex() != index
          || !(time > lastCapture && time >= newest && time <= now)
          || now - time > MAX_AGE_SECONDS) {
        continue;
      }
      var center = project(frame);
      if (center.isEmpty() && target == Target.ROBOT) {
        continue;
      }
      if (time > newest) {
        centers.clear();
        newest = time;
      }
      center.ifPresent(centers::add);
    }

    if (newest > lastCapture) {
      lastCapture = newest;
      return new ObjectObservation(newest, centers);
    }

    // 无新曝光时不重新投影。位姿重置会清掉尚未超龄的历史。
    if (now < lastCapture
        || now - lastCapture > MAX_AGE_SECONDS
        || poseState.getPoseAt(lastCapture).isEmpty()) {
      return EMPTY;
    }
    return latest;
  }

  private Optional<Pose3d> project(RobotDetectionFrame frame) {
    var model = camera.parameters;
    if (frame.classId() != model.classId()
        || !(frame.confidence() >= model.minConfidence() && frame.confidence() <= 1)
        || !(frame.pitchDeg() > -90 && frame.pitchDeg() < 0)
        || !(Math.abs(frame.yawDeg()) < 90)) {
      return Optional.empty();
    }

    var pose = poseState.getPoseAt(frame.captureTime());
    if (pose.isEmpty()) {
      return Optional.empty();
    }
    double distance =
        PhotonUtils.calculateDistanceToTargetMeters(
            camera.robotToCamera.getZ(), model.height(), 0, Math.toRadians(frame.pitchDeg()));
    if (!(distance >= model.minDistance() && distance <= model.maxDistance())) {
      return Optional.empty();
    }

    // PhotonVision 的 yaw 向右为正，WPILib 的旋转向左为正。
    var lens = new Pose3d(pose.get()).transformBy(camera.robotToCamera).toPose2d();
    var delta =
        PhotonUtils.estimateCameraToTargetTranslation(
            distance, Rotation2d.fromDegrees(-frame.yawDeg()));
    var center = lens.getTranslation().plus(delta.rotateBy(lens.getRotation()));
    if (!FieldGeometry.contains(field, center.getX(), center.getY(), 0)) {
      return Optional.empty();
    }
    return Optional.of(new Pose3d(center.getX(), center.getY(), model.height(), Rotation3d.ZERO));
  }
}
