// 车辆与地面道具各用自己的镜头和标定，共用曝光位姿投影。
// 空的车辆帧不续期。新道具帧没有匹配目标时立即撤销旧道具位置。
package frc.robot.subsystems.vision;

import frc.robot.field.FieldGeometry;
import frc.robot.lib.vision.RobotDetectionFrame;
import frc.robot.robotstate.GamePieceState.GroundObservation;
import frc.robot.robotstate.ObstacleState;
import frc.robot.robotstate.ObstacleState.Snapshot;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.vision.VisionAssembly.ObjectCameraInputs;
import frc.robot.subsystems.vision.VisionIO.VisionIOInputs;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import org.photonvision.PhotonUtils;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;

final class ObjectDetector {
  private static final double MAX_AGE_SECONDS = .15;

  private final Field field;
  private final ObjectCameraInputs robots;
  private final ObjectCameraInputs pieces;
  private final PoseState poseState;
  private final ObstacleState obstacles;
  private GroundObservation ground = GroundObservation.EMPTY;
  private double lastGroundTime = Double.NEGATIVE_INFINITY;

  ObjectDetector(
      Field field,
      ObjectCameraInputs robots,
      ObjectCameraInputs pieces,
      PoseState poseState,
      ObstacleState obstacles) {
    this.field = field;
    this.robots = robots;
    this.pieces = pieces;
    this.poseState = poseState;
    this.obstacles = obstacles;
  }

  Optional<GroundObservation> update(VisionIOInputs inputs, double now) {
    var previous = obstacles.getSnapshot();
    var vehicles = latest(inputs, robots, now, previous.captureTime());
    if (vehicles.isPresent()) {
      var frame = vehicles.get();
      obstacles.accept(new Snapshot(frame.time(), frame.centers()));
    } else {
      obstacles.accept(
          valid(inputs, robots, now, previous.captureTime()) ? previous : Snapshot.EMPTY);
    }

    if (pieces.name.isEmpty()) {
      return Optional.empty();
    }
    var observations = latest(inputs, pieces, now, lastGroundTime);
    if (observations.isPresent()) {
      var frame = observations.get();
      lastGroundTime = frame.time();
      var centers =
          frame.centers().stream()
              .map(p -> new Pose3d(p.getX(), p.getY(), pieces.parameters.height(), Rotation3d.ZERO))
              .toList();
      ground = new GroundObservation(lastGroundTime, centers);
    } else if (!valid(inputs, pieces, now, ground.captureTime())) {
      ground = GroundObservation.EMPTY;
    }
    return Optional.of(ground);
  }

  private boolean valid(VisionIOInputs inputs, ObjectCameraInputs camera, double now, double time) {
    int index = Arrays.asList(inputs.cameras).indexOf(camera.name);
    return index >= 0
        && inputs.connected[index]
        && poseState.precise()
        && time <= now
        && now - time <= MAX_AGE_SECONDS
        && poseState.getPoseAt(time).isPresent();
  }

  private record Exposure(double time, List<Translation2d> centers) {}

  private Optional<Exposure> latest(
      VisionIOInputs inputs, ObjectCameraInputs camera, double now, double after) {
    int index = Arrays.asList(inputs.cameras).indexOf(camera.name);
    if (index < 0 || !inputs.connected[index] || !poseState.precise()) {
      return Optional.empty();
    }
    var centers = new ArrayList<Translation2d>();
    double latest = Double.NEGATIVE_INFINITY;
    for (var frame : inputs.robotDetections) {
      double time = frame.captureTime();
      if (frame.cameraIndex() != index
          || !Double.isFinite(time)
          || time <= after
          || time < latest
          || time > now
          || now - time > MAX_AGE_SECONDS) {
        continue;
      }
      var center = project(camera, frame);
      // 车辆保留最新有效曝光。道具的空帧也是观测，必须整组替换。
      if (center.isEmpty() && camera == robots) {
        continue;
      }
      if (time > latest) {
        centers.clear();
        latest = time;
      }
      center.ifPresent(centers::add);
    }
    return Double.isFinite(latest) ? Optional.of(new Exposure(latest, centers)) : Optional.empty();
  }

  private Optional<Translation2d> project(ObjectCameraInputs camera, RobotDetectionFrame frame) {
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
