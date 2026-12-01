// 持有视觉模块的相机配置及 A/B 差异，并提供模块配置的日志记录与恢复。
// 只含相机外参与标定状态，不含运行实例或采样状态。
package frc.robot.subsystems.vision;

import com.google.gson.Gson;
import frc.robot.util.Checksums;
import java.util.HashSet;
import java.util.List;

/** 不可变相机配置；运行实例与采样状态各自独立，不在此保存。 */
public record VisionConfig(String id, List<Camera> cameras) {

  /** 相机外参（m/rad）与标定状态；曝光时刻的位姿求解在 FrameObservation。 */
  public record Camera(
      String name,
      String backend,
      boolean commissioned,
      double x,
      double y,
      double z,
      double roll,
      double pitch,
      double yaw) {
    public Camera {
      if (name == null || name.isBlank() || !"PhotonVision".equals(backend)) {
        throw new IllegalArgumentException("Camera identity");
      }
      for (double v : new double[] {x, y, z, roll, pitch, yaw}) {
        if (!Double.isFinite(v)) {
          throw new IllegalArgumentException("Camera extrinsic");
        }
      }
      if (z <= 0) {
        throw new IllegalArgumentException("Camera height");
      }
    }
  }

  public VisionConfig {
    cameras = List.copyOf(cameras);
    var names = new HashSet<String>();
    for (var c : cameras) {
      if (!names.add(c.name())) {
        throw new IllegalArgumentException("Duplicate camera name");
      }
    }
  }

  public String json() {
    return new Gson().toJson(this);
  }

  public String checksum() {
    return Checksums.sha256(json());
  }

  public static VisionConfig fromJson(String json) {
    VisionConfig config;
    try {
      config = new Gson().fromJson(json, VisionConfig.class);
    } catch (RuntimeException e) {
      throw new IllegalArgumentException("Invalid saved vision config", e);
    }
    if (config == null) {
      throw new IllegalArgumentException("Invalid saved vision config: expected an object");
    }
    return config;
  }

  /** CombatA 相机配置；当前为未标定示例，commissioning 后替换实测值。 */
  public static VisionConfig combatA() {
    return create("6766-A");
  }

  /** CombatB 相机配置；参数未齐，保持未配置，不创建真实相机。 */
  public static VisionConfig combatB() {
    return create("12429-B");
  }

  private static VisionConfig create(String id) {
    return new VisionConfig(
        id,
        List.of(
            new Camera("front-left", "PhotonVision", false, .25, .2, .5, 0, 0, .35),
            new Camera("front-right", "PhotonVision", false, .25, -.2, .5, 0, 0, -.35),
            new Camera("rear", "PhotonVision", false, -.25, 0, .5, 0, 0, Math.PI)));
  }
}
