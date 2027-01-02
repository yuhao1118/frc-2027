// 每个物体镜头独立按曝光时间去重、投影并发布同帧的全部场地中心。
// 每路按配置处理空帧，旧帧不能续期。
package frc.robot.subsystems.vision;

import frc.robot.field.FieldGeometry;
import frc.robot.lib.vision.ObjectDetectionFrame;
import frc.robot.lib.vision.ObjectObservation;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.vision.VisionAssembly.ObjectCamera;
import frc.robot.subsystems.vision.VisionConfig.OnMiss;
import frc.robot.subsystems.vision.VisionIO.VisionIOInputs;
import java.util.ArrayList;
import java.util.Optional;
import java.util.function.Consumer;
import org.photonvision.PhotonUtils;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

final class ObjectDetector {
  private static final double MAX_AGE_SECONDS = .15;

  private final Field field;
  private final PoseState poseState;
  private final ObjectCamera camera;
  private final Consumer<ObjectObservation> publish;
  private ObjectObservation latest = ObjectObservation.EMPTY;
  // 失效清空结果时仍保留已处理时刻，避免重连后重复帧复活。
  private double lastCapture = Double.NEGATIVE_INFINITY;

  ObjectDetector(
      Field field, PoseState poseState, ObjectCamera camera, Consumer<ObjectObservation> publish) {
    this.field = field;
    this.poseState = poseState;
    this.camera = camera;
    this.publish = publish;
  }

  void update(VisionIOInputs inputs, double now) {
    int index = camera.index();
    if (index >= inputs.connected.length || !inputs.connected[index] || !poseState.precise()) {
      latest = ObjectObservation.EMPTY;
    } else {
      latest = observe(inputs, now);
    }
    publish.accept(latest);
  }

  private ObjectObservation observe(VisionIOInputs inputs, double now) {
    var centers = new ArrayList<Translation2d>();
    double newest = Double.NEGATIVE_INFINITY;
    for (var frame : inputs.objectDetections) {
      double time = frame.captureTime();
      if (frame.cameraIndex() != camera.index()
          || !(time > lastCapture && time >= newest && time <= now)
          || now - time > MAX_AGE_SECONDS) {
        continue;
      }
      var center = project(frame);
      if (center.isEmpty() && camera.detection().onMiss() == OnMiss.HOLD) {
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
      return ObjectObservation.EMPTY;
    }
    return latest;
  }

  private Optional<Translation2d> project(ObjectDetectionFrame frame) {
    var model = camera.detection();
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
            camera.robotToCamera().getZ(), model.height(), 0, Math.toRadians(frame.pitchDeg()));
    if (!(distance >= model.minDistance() && distance <= model.maxDistance())) {
      return Optional.empty();
    }

    // PhotonVision 的 yaw 向右为正，WPILib 的旋转向左为正。
    var lens = new Pose3d(pose.get()).transformBy(camera.robotToCamera()).toPose2d();
    var delta =
        PhotonUtils.estimateCameraToTargetTranslation(
            distance, Rotation2d.fromDegrees(-frame.yawDeg()));
    var center = lens.getTranslation().plus(delta.rotateBy(lens.getRotation()));
    if (!FieldGeometry.contains(field, center.getX(), center.getY(), 0)) {
      return Optional.empty();
    }
    return Optional.of(center);
  }
}
