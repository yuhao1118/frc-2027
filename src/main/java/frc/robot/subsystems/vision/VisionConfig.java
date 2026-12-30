// 一份配置同时决定实车与仿真接入哪些相机。
// 逻辑名用于日志和逐相机去重，设备名用于连接，安装变换从机器人指向镜头。
package frc.robot.subsystems.vision;

import frc.robot.lib.vision.AprilTagNoise;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

public record VisionConfig(String id, List<Camera> cameras) {
  public enum Backend {
    PHOTONVISION,
    LIMELIGHT
  }

  // 原三台镜头的训练初值，新增设备可独立标定。
  public static final AprilTagNoise DEFAULT_NOISE = new AprilTagNoise(.05, .03, .15, .05);

  /** 对应实车模型的保险杠类别。高度为框中心离地高度，距离为水平面内量程。 */
  public record Detection(
      int classId, double minConfidence, double height, double minDistance, double maxDistance) {
    public Detection {
      if (classId < 0
          || !(minConfidence >= 0 && minConfidence <= 1)
          || !(height > 0 && Double.isFinite(height))
          || !(minDistance > 0 && maxDistance > minDistance && Double.isFinite(maxDistance))) {
        throw new IllegalArgumentException("Invalid robot detection parameters");
      }
    }
  }

  // 训练车保险杠距地 50.8–177.8 mm，检测整圈框的中高。
  static final Detection PRACTICE_BUMPER = new Detection(0, .5, .1143, 1, 5);

  public record Camera(
      String name,
      Backend backend,
      String deviceName,
      Transform3d robotToCamera,
      AprilTagNoise noise,
      Optional<Detection> detection) {
    public Camera {
      if (name.isBlank()
          || deviceName.isBlank()
          || name.contains("/")
          || deviceName.contains("/")) {
        throw new IllegalArgumentException("Invalid camera or device name: " + name);
      }

      Objects.requireNonNull(backend);
      Objects.requireNonNull(robotToCamera);
      Objects.requireNonNull(noise);
      if (detection.isPresent()) {
        var rotation = robotToCamera.getRotation();
        if (backend != Backend.PHOTONVISION
            || rotation.getX() != 0
            || rotation.getY() != 0
            || !(robotToCamera.getZ() > detection.get().height())) {
          throw new IllegalArgumentException(
              "Robot camera must be level and above the bumper: " + name);
        }
      }
    }

    public Camera(
        String name,
        Backend backend,
        String deviceName,
        Transform3d robotToCamera,
        AprilTagNoise noise) {
      this(name, backend, deviceName, robotToCamera, noise, Optional.empty());
    }

    public Camera(String name, Backend backend, String deviceName, Transform3d robotToCamera) {
      this(name, backend, deviceName, robotToCamera, DEFAULT_NOISE);
    }
  }

  public VisionConfig {
    cameras = List.copyOf(cameras);
    if (cameras.stream().filter(camera -> camera.detection().isPresent()).count() > 1) {
      throw new IllegalArgumentException("Only one robot camera is supported");
    }
    var names = new HashSet<String>();
    var devices = new HashSet<String>();

    for (var camera : cameras) {
      if (!names.add(camera.name()) || !devices.add(camera.backend() + "/" + camera.deviceName())) {
        throw new IllegalArgumentException("Duplicate camera or device: " + camera.name());
      }
    }
  }

  VisionConfig withPracticeRobotCamera() {
    var all = new ArrayList<>(cameras);
    all.add(
        new Camera(
            "robot-front",
            Backend.PHOTONVISION,
            "robot-front",
            new Transform3d(.25, 0, .50, Rotation3d.ZERO),
            DEFAULT_NOISE,
            Optional.of(PRACTICE_BUMPER)));
    return new VisionConfig(id, all);
  }

  public static VisionConfig combatA() {
    return create("6766-A");
  }

  public static VisionConfig combatB() {
    return create("12429-B");
  }

  private static VisionConfig create(String id) {
    return new VisionConfig(
        id,
        List.of(
            photon("front-left", .25, .2, .35),
            photon("front-right", .25, -.2, -.35),
            photon("rear", -.25, 0, Math.PI)));
  }

  private static Camera photon(String name, double x, double y, double yaw) {
    return new Camera(
        name, Backend.PHOTONVISION, name, new Transform3d(x, y, .5, new Rotation3d(0, 0, yaw)));
  }
}
