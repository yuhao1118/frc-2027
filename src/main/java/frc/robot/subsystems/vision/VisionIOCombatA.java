// CombatA 真实视觉 IO：按 CombatA 相机配置组合 PhotonVision 相机。
// 所有配置相机默认接入真实 PhotonCamera，断连由 Connected 展示。
package frc.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;
import org.photonvision.PhotonCamera;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Rotation2d;

/** CombatA 的真实视觉 IO；相机组合由 VisionConfig.combatA() 决定。 */
public final class VisionIOCombatA extends VisionIOGroup {
  public VisionIOCombatA(Field field, DoubleFunction<Optional<Rotation2d>> heading) {
    super(buildCameras(VisionConfig.combatA(), field, heading));
  }

  // 按配置构造全部相机；CombatB 复用同一构造逻辑。
  static List<VisionIO> buildCameras(
      VisionConfig config, Field field, DoubleFunction<Optional<Rotation2d>> heading) {
    var cameras = new ArrayList<VisionIO>();
    for (var camera : config.cameras()) {
      cameras.add(
          new VisionIOPhotonVision(new PhotonCamera(camera.name()), camera, field, heading));
    }
    return cameras;
  }
}
