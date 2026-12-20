// CombatB 真实底盘 IO：绑定 CombatB 配置，复用共用 Phoenix 后端。
// 12429 使用独立的轮组常量，装配层按实车代号选用本类。
package frc.robot.subsystems.drive;

import frc.robot.generated.TunerConstants12429;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;

/** CombatB 的真实底盘 IO；配置由 DriveConfig.combatB() 一次绑定。 */
public final class DriveIOCombatB extends DriveIOPhoenix {
  public DriveIOCombatB(TalonFXLimitWriter limitWriter) {
    super(
        limitWriter,
        DriveConfig.combatB(),
        TunerConstants12429.DrivetrainConstants,
        TunerConstants12429.FrontLeft,
        TunerConstants12429.FrontRight,
        TunerConstants12429.BackLeft,
        TunerConstants12429.BackRight);
  }
}
