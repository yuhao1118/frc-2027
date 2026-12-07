// 持料事实枚举：保存最后确认归属，与实时观测 hasObject/hasCoral 分开。
// 有效摄入/转运确认时更新、有效放料清空后置 NONE、模式切换保留。
package frc.robot.subsystems.superstructure;

/** 持料归属：协调器仅用有效观测确认物料变化时更新。 */
public enum HeldPiece {
  NONE,
  CORAL_ARM,
  CORAL_INTAKE,
  ALGAE_ARM
}
