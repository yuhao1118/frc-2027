// 持有视觉模块的相机外参及 A/B 标定状态。
// 配置集合不可变；设备实例、求解与采样状态归各自 IO。
package frc.robot.subsystems.vision;

import java.util.List;

/** 不可变相机配置；曝光时刻的位姿求解在 FrameObservation。 */
public record VisionConfig(String id, List<Camera> cameras) {
  public record Camera(
      String name,
      boolean commissioned,
      double x,
      double y,
      double z,
      double roll,
      double pitch,
      double yaw) {}

  public VisionConfig {
    cameras = List.copyOf(cameras);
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
            new Camera("front-left", false, .25, .2, .5, 0, 0, .35),
            new Camera("front-right", false, .25, -.2, .5, 0, 0, -.35),
            new Camera("rear", false, -.25, 0, .5, 0, 0, Math.PI)));
  }
}
