// CombatA 真实底盘 IO：绑定 CombatA 配置，复用共用 Phoenix 后端。
// 装配层按代号选用；未 commissioning 时装配层不创建本类。
package frc.robot.subsystems.drive;

/** CombatA 的真实底盘 IO；配置由 DriveConfig.combatA() 一次绑定。 */
public final class DriveIOCombatA extends DriveIOPhoenix {
  public DriveIOCombatA() {
    super(DriveConfig.combatA());
  }
}
