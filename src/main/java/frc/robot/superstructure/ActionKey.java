// 当前动作的启动键身份：根图用它判断"保持/释放"，同一动作链（如 Y 摄入→转运）共用一个 ActionKey；
// 切阶段时按需切换（如 LT 准备→RB 得分）。
package frc.robot.superstructure;

/** 动作身份：哪个键"拥有"当前动作，用于释放判定与续接判定。 */
public enum ActionKey {
  /** 不看动作键：Idle 类状态和协调状态没有保持要求。 */
  NONE,
  /** 沿用上一个状态的动作键：转运链的中间状态可能由不同的键进入。 */
  CARRIED,
  RT,
  A,
  Y,
  LT,
  RB
}
