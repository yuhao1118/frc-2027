// 当前动作的启动键身份：状态机用它判断"保持/释放"，而非每周期重解析 WantedState。
// 同一动作链（如 Y 摄入→转运）共用一个 ActionKey；切阶段时按需切换（如 LT 准备→RB 得分）。
package frc.robot.subsystems.superstructure;

/** 动作身份：哪个键"拥有"当前动作，用于释放判定与续接判定。 */
enum ActionKey {
  NONE,
  RT,
  A,
  Y,
  LT,
  RB;

  /** 该键在本周期输入中是否按住；NONE 视为恒按住（无保持要求的状态用）。 */
  static boolean isHeld(SuperstructureInputs inputs, ActionKey key) {
    return switch (key) {
      case RT -> inputs.rt();
      case A -> inputs.a();
      case Y -> inputs.y();
      case LT -> inputs.lt();
      case RB -> inputs.rb();
      case NONE -> true;
    };
  }
}
