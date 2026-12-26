// CombatB 真实底盘 IO：绑定 CombatB 配置，复用共用 Phoenix 后端。
// B 与 A 同型基线；装配层按代号选用，实车代号直接创建本类。
package frc.robot.subsystems.drive;

import frc.robot.Constants.Mode;
import frc.robot.generated.TunerConstants12429;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;

/** CombatB 的真实底盘 IO；配置由 DriveConfig.combatB() 一次绑定。 */
public final class DriveIOCombatB extends DriveIOPhoenix {
  public DriveIOCombatB(DriveConfig config, TalonFXLimitWriter limitWriter) {
    super(
        limitWriter,
        config,
        TunerConstants12429.DrivetrainConstants,
        DriveAssembly.modules(Mode.COMBAT_B, config));
  }
}
