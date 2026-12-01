// CombatB 真实灯效 IO：绑定 CombatB 配置，复用共用 CANdle 后端。
// 参数未齐时保持未配置，装配层不创建本类。
package frc.robot.subsystems.lights;

/** CombatB 的真实灯效 IO；配置由 LightsConfig.combatB() 一次绑定。 */
public final class LightsIOCombatB extends LightsIOCANdle {
  public LightsIOCombatB() {
    super(LightsConfig.combatB());
  }
}
