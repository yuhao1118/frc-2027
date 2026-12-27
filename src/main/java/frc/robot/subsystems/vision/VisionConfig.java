// 一份配置同时决定实车与仿真接入哪些相机。
// 逻辑名用于日志和逐相机去重，设备名用于连接，安装变换从机器人指向镜头。
package frc.robot.subsystems.vision;

import frc.robot.lib.vision.AprilTagNoise;
import java.util.HashSet;
import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

public record VisionConfig(String id, List<Camera> cameras) {
  public enum Backend {
    PHOTONVISION,
    LIMELIGHT
  }

  // 原三台镜头的训练初值，新增设备可独立标定。
  public static final AprilTagNoise DEFAULT_NOISE = new AprilTagNoise(.05, .03, .15, .05);

  public record Camera(
      String name,
      Backend backend,
      String deviceName,
      Transform3d robotToCamera,
      AprilTagNoise noise) {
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
    }

    public Camera(String name, Backend backend, String deviceName, Transform3d robotToCamera) {
      this(name, backend, deviceName, robotToCamera, DEFAULT_NOISE);
    }
  }

  public VisionConfig {
    cameras = List.copyOf(cameras);
    var names = new HashSet<String>();
    var devices = new HashSet<String>();

    for (var camera : cameras) {
      if (!names.add(camera.name()) || !devices.add(camera.backend() + "/" + camera.deviceName())) {
        throw new IllegalArgumentException("Duplicate camera or device: " + camera.name());
      }
    }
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
