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

  public enum Target {
    ROBOT,
    GAME_PIECE
  }

  /** 用途只决定投影交给谁。日志沿用 Detection 的五个标定参数。 */
  public record ObjectDetection(Target target, Detection parameters) {
    public ObjectDetection {
      Objects.requireNonNull(target);
      Objects.requireNonNull(parameters);
    }
  }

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

  // 2026 训练样例的道具分组和相机输入键，沿用已有训练日志。
  public static final String GAME_PIECE_KEY = "fuel";
  static final String GAME_PIECE_CAMERA_LOG = "Vision/FuelCamera";
  static final Detection PRACTICE_FUEL = new Detection(0, .5, .075, .45, 2.5);

  public record Camera(
      String name,
      Backend backend,
      String deviceName,
      Transform3d robotToCamera,
      AprilTagNoise noise,
      Optional<ObjectDetection> detection) {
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
            || !(robotToCamera.getZ() > detection.get().parameters().height())) {
          throw new IllegalArgumentException(
              "Object camera must be level and above its target: " + name);
        }
      }
    }

    public Camera(String name, Backend backend, String deviceName, Transform3d robotToCamera) {
      this(name, backend, deviceName, robotToCamera, DEFAULT_NOISE, Optional.empty());
    }

    public Camera withDetection(Target target, Detection parameters) {
      return new Camera(
          name,
          backend,
          deviceName,
          robotToCamera,
          noise,
          Optional.of(new ObjectDetection(target, parameters)));
    }
  }

  public VisionConfig {
    cameras = List.copyOf(cameras);
    var targets = new HashSet<Target>();
    var names = new HashSet<String>();
    var devices = new HashSet<String>();

    for (var camera : cameras) {
      if (camera.detection().isPresent() && !targets.add(camera.detection().get().target())) {
        throw new IllegalArgumentException(
            "Duplicate object camera for " + camera.detection().get().target());
      }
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
    all.add(front.withDetection(Target.ROBOT, PRACTICE_BUMPER));
    return new VisionConfig(id, all);
  }

  VisionConfig withPracticeGamePieceCamera() {
    var all = new ArrayList<>(cameras);
    var front =
        new Camera(
            "fuel-front",
            Backend.PHOTONVISION,
            "fuel-front",
            new Transform3d(.25, 0, .32, Rotation3d.ZERO));
    all.add(front.withDetection(Target.GAME_PIECE, PRACTICE_FUEL));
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
