// CombatA 真实灯效 IO：绑定 CombatA 配置，复用共用 CANdle 后端。
// 装配层按代号选用；未 commissioning 时不创建本类。
package frc.robot.subsystems.lights;

/** CombatA 的真实灯效 IO；配置由 LightsConfig.combatA() 一次绑定。 */
public final class LightsIOCombatA extends LightsIOCANdle {
  public LightsIOCombatA() {
    super(LightsConfig.combatA());
  }
}
