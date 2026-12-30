// 用已记录的保险杠框和曝光时的本车估计计算场地中心，整帧更新障碍。
// 空帧不续期，断连、定位失准或重置立即撤销旧观测。
package frc.robot.subsystems.vision;

import frc.robot.field.FieldGeometry;
import frc.robot.lib.vision.RobotDetectionFrame;
import frc.robot.robotstate.ObstacleState;
import frc.robot.robotstate.ObstacleState.Snapshot;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.vision.VisionAssembly.RobotCameraInputs;
import frc.robot.subsystems.vision.VisionIO.VisionIOInputs;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Optional;
import org.photonvision.PhotonUtils;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

final class RobotDetector {
  private static final double MAX_AGE_SECONDS = .15;

  private final Field field;
  private final RobotCameraInputs camera;
  private final PoseState poseState;
  private final ObstacleState obstacles;

  RobotDetector(
      Field field, RobotCameraInputs camera, PoseState poseState, ObstacleState obstacles) {
    this.field = field;
    this.camera = camera;
    this.poseState = poseState;
    this.obstacles = obstacles;
  }

  void update(VisionIOInputs inputs, double now) {
    int index = Arrays.asList(inputs.cameras).indexOf(camera.name);
    if (index < 0 || !inputs.connected[index] || !poseState.precise()) {
      obstacles.accept(Snapshot.EMPTY);
      return;
    }

    var previous = obstacles.getSnapshot();
    var centers = new ArrayList<Translation2d>();
    double latest = Double.NEGATIVE_INFINITY;
    for (var frame : inputs.robotDetections) {
      double time = frame.captureTime();
      boolean alreadyProcessed = time <= previous.captureTime();
      boolean olderInBatch = time < latest;
      boolean outsideWindow = time > now || now - time > MAX_AGE_SECONDS;
      if (frame.cameraIndex() != index || alreadyProcessed || olderInBatch || outsideWindow) {
        continue;
      }
      var center = project(frame);
      if (center.isEmpty()) {
        continue;
      }
      // 同一曝光可有多辆车。更新的有效曝光整体替换上一帧。
      if (time > latest) {
        centers.clear();
        latest = time;
      }
      centers.add(center.get());
    }

    var next = previous;
    if (now - previous.captureTime() > MAX_AGE_SECONDS
        || poseState.getPoseAt(previous.captureTime()).isEmpty()) {
      next = Snapshot.EMPTY;
    }
    if (!centers.isEmpty()) {
      next = new Snapshot(latest, centers);
    }
    obstacles.accept(next);
  }

  private Optional<Translation2d> project(RobotDetectionFrame frame) {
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
    return Optional.of(center).filter(p -> FieldGeometry.contains(field, p.getX(), p.getY(), 0));
  }
}
