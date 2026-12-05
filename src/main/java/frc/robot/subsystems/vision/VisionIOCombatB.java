// CombatB 真实视觉 IO：按 CombatB 相机配置组合 PhotonVision 相机。
// 复用 CombatA 的 buildCameras 构造逻辑，所有配置相机默认接入真实 PhotonCamera。
package frc.robot.subsystems.vision;

import java.util.Optional;
import java.util.function.DoubleFunction;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Rotation2d;

/** CombatB 的真实视觉 IO；相机组合由 VisionConfig.combatB() 决定。 */
public final class VisionIOCombatB extends VisionIOGroup {
  public VisionIOCombatB(Field field, DoubleFunction<Optional<Rotation2d>> heading) {
    super(VisionIOCombatA.buildCameras(VisionConfig.combatB(), field, heading));
  }
}
