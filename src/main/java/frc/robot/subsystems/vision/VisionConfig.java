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

  public enum OnMiss {
    HOLD,
    CLEAR
  }

  /** 用途选择接收方。新曝光无有效框时，保留上次观测至过期或立即清空。高度仅用于测距。 */
  public record Detection(
      Target target,
      OnMiss onMiss,
      int classId,
      double minConfidence,
      double height,
      double minDistance,
      double maxDistance) {
    public Detection {
      Objects.requireNonNull(target);
      Objects.requireNonNull(onMiss);
      if (classId < 0
          || !(minConfidence >= 0 && minConfidence <= 1)
          || !(height > 0 && Double.isFinite(height))
          || !(minDistance > 0 && maxDistance > minDistance && Double.isFinite(maxDistance))) {
        throw new IllegalArgumentException("Invalid object detection parameters");
      }
    }
  }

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
              "Object camera must be level and above its target: " + name);
        }
      }
    }

    public Camera(String name, Backend backend, String deviceName, Transform3d robotToCamera) {
      this(name, backend, deviceName, robotToCamera, DEFAULT_NOISE, Optional.empty());
    }

    public Camera withDetection(Detection detection) {
      return new Camera(name, backend, deviceName, robotToCamera, noise, Optional.of(detection));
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

  public VisionConfig withCamera(Camera camera) {
    var all = new ArrayList<>(cameras);
    all.add(camera);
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
