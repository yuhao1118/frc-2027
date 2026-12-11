// 上层流程的数值：状态表里各个状态使用的电梯高度（米），沿用 1778 的流程取值。
// 手臂和 intake 的目标姿态是各自机构枚举里的角度；到位、超时和物料的阈值在各自机构的 Config 里。
package frc.robot.superstructure;

/** 上层流程的数值：只放数据。 */
public final class SuperstructureConstants {
  // 空载、转运和源站取料。
  public static final double DOWN = 0.0;
  public static final double PRE_HANDOFF = 0.9144;
  public static final double HANDOFF = 0.84455;
  public static final double SOURCE_INTAKE = 1.3462;

  // L1 槽位。
  public static final double TROUGH = 0.9652;

  // Coral L2 到 L4：准备、下压得分、得分后回收。
  public static final double L2 = 0.381;
  public static final double L3 = 0.78410054;
  public static final double L4 = 1.381125;
  public static final double SCORE_L2 = 0.2921;
  public static final double SCORE_L3 = 0.69520054;
  public static final double SCORE_L4 = 1.355725;
  public static final double POST_L2 = 0.2921;
  public static final double POST_L3 = 0.2286;

  // Algae：取料、持料待机、地面取料和两个得分目标。
  public static final double LOW_ALGAE = 0.56515;
  public static final double HIGH_ALGAE = 0.96825054;
  public static final double ALGAE_REST = 0.381;
  public static final double GROUND_ALGAE_INTAKE = 0.14;
  public static final double BARGE = 1.393825;
  public static final double PROCESSOR = 0.508;

  private SuperstructureConstants() {}
}
