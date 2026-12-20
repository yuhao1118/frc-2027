// CombatA 真实底盘 IO：绑定 CombatA 配置，复用共用 Phoenix 后端，使用官方生成的增益。
// 装配层按代号选用；实车代号直接创建本类。
package frc.robot.subsystems.drive;

import frc.robot.generated.TunerConstants6766;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;

/** CombatA 的真实底盘 IO；配置由 DriveConfig.combatA() 一次绑定，增益由 native 构造应用。 */
public final class DriveIOCombatA extends DriveIOPhoenix {
  public DriveIOCombatA(TalonFXLimitWriter limitWriter) {
    super(
        limitWriter,
        DriveConfig.combatA(),
        TunerConstants6766.DrivetrainConstants,
        TunerConstants6766.FrontLeft,
        TunerConstants6766.FrontRight,
        TunerConstants6766.BackLeft,
        TunerConstants6766.BackRight);
  }
}
