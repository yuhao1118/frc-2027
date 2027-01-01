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

  // 基础系数沿用 6328 的 2026 初值，保留本车下限，各镜头可独立标定。
  public static final AprilTagNoise DEFAULT_NOISE = new AprilTagNoise(.01, .03, .03, .05);

  /** 独立物体镜头的模型参数。高度为框中心离地高度，距离为水平面内量程。 */
  public record Detection(
      int classId, double minConfidence, double height, double minDistance, double maxDistance) {
    public Detection {
      if (classId < 0
          || !(minConfidence >= 0 && minConfidence <= 1)
          || !(height > 0 && Double.isFinite(height))
          || !(minDistance > 0 && maxDistance > minDistance && Double.isFinite(maxDistance))) {
        throw new IllegalArgumentException("Invalid object detection parameters");
      }
    }
  }

  // 训练车保险杠距地 50.8–177.8 mm，检测整圈框的中高。
  static final Detection PRACTICE_BUMPER = new Detection(0, .5, .1143, 1, 5);

  static final Detection PRACTICE_FUEL = new Detection(0, .5, .075, .45, 2.5);

  public record Camera(
      String name,
      Backend backend,
      String deviceName,
      Transform3d robotToCamera,
      AprilTagNoise noise,
      Optional<Detection> robotDetection,
      Optional<Detection> fuelDetection) {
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
      if (robotDetection.isPresent() && fuelDetection.isPresent()) {
        throw new IllegalArgumentException("Use separate cameras for robots and fuel");
      }
      var detection = robotDetection.or(() -> fuelDetection);
      if (detection.isPresent()) {
        var rotation = robotToCamera.getRotation();
        if (backend != Backend.PHOTONVISION
            || rotation.getX() != 0
            || rotation.getY() != 0
            || !(robotToCamera.getZ() > detection.get().height())) {
          throw new IllegalArgumentException(
              "Object camera must be level and above its target: " + name);
        }
      }
    }

    public Camera(String name, Backend backend, String deviceName, Transform3d robotToCamera) {
      this(
          name,
          backend,
          deviceName,
          robotToCamera,
          DEFAULT_NOISE,
          Optional.empty(),
          Optional.empty());
    }

    public Camera withRobotDetection(Detection parameters) {
      return new Camera(
          name, backend, deviceName, robotToCamera, noise, Optional.of(parameters), fuelDetection);
    }

    public Camera withFuelDetection(Detection parameters) {
      return new Camera(
          name, backend, deviceName, robotToCamera, noise, robotDetection, Optional.of(parameters));
    }

    public Optional<Detection> detection() {
      return robotDetection.or(() -> fuelDetection);
    }
  }

  public VisionConfig {
    cameras = List.copyOf(cameras);
    if (cameras.stream().filter(camera -> camera.fuelDetection().isPresent()).count() > 1) {
      throw new IllegalArgumentException("Only one fuel camera is supported");
    }
    if (cameras.stream().filter(camera -> camera.robotDetection().isPresent()).count() > 1) {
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
    var front =
        new Camera(
            "robot-front",
            Backend.PHOTONVISION,
            "robot-front",
            new Transform3d(.25, 0, .50, Rotation3d.ZERO));
    all.add(front.withRobotDetection(PRACTICE_BUMPER));
    return new VisionConfig(id, all);
  }

  VisionConfig withPracticeFuelCamera() {
    var all = new ArrayList<>(cameras);
    var front =
        new Camera(
            "fuel-front",
            Backend.PHOTONVISION,
            "fuel-front",
            new Transform3d(.25, 0, .32, Rotation3d.ZERO));
    all.add(front.withFuelDetection(PRACTICE_FUEL));
    return new VisionConfig(id, all);
  }

  public static VisionConfig combatA() {
    // 2026-12-30 6766 实测：车架半长/宽 0.368 m，镜头前伸 4 cm、距右侧 39.5 cm。
    // 相机倒装并上仰 15°，网页旋转未生效，由安装外参补偿；另两台保留原配置。
    var frontRightMount =
        new Transform3d(0.408, 0.027, 0.176, new Rotation3d(Math.PI, Math.toRadians(-15.0), 0));
    return new VisionConfig(
        "6766-A",
        List.of(
            photon("front-left", .25, .2, .35),
            new Camera("front-right", Backend.PHOTONVISION, "Front_Right", frontRightMount),
            photon("rear", -.25, 0, Math.PI)));
  }

  public static VisionConfig combatB() {
    return new VisionConfig(
        "12429-B",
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
