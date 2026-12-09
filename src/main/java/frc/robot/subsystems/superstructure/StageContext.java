// 阶段机与协调器之间的窄接口：暴露每周期只读快照与受控写入，避免阶段机直接持协调器全态。
// 协调器实现本接口；Coral/Algae 阶段机仅通过它读状态、提交转换与物料确认。
package frc.robot.subsystems.superstructure;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.superstructure.SuperstructureState.SystemState;

/** 阶段机访问协调器状态与受控写入的边界。 */
interface StageContext {
  SuperstructureInputs inputs();

  double now();

  SystemState state();

  /** 本周期 stageReady（measured 比锁定 stageTarget + 稳定持续 0.15s）。 */
  boolean ready();

  SelectionState selection();

  Elevator elevator();

  Arm arm();

  Intake intake();

  /** arm 观测有效：connected 且上一周期实际 roller 非 Off。 */
  boolean armObservationValid();

  /** intake 观测有效：connected 且上一周期实际 roller 非 Off。 */
  boolean intakeObservationValid();

  /** arm 清空确认：连续低电流 + HasObject=false + 非 25A 卡料。 */
  boolean clearingConfirmedArm();

  /** intake L1 清空确认：有效 linebreak=true（无料）。 */
  boolean clearingConfirmedIntake();

  /** L2/L3 Place→After 门： reef 安全放置距离达成（定位不可信时 false）。 */
  boolean atSafePlacementDistance();

  /** 当前动作身份（PRE_TRANSFER/HANDOFF 的 holdKey 可能是 Y 或 LT，由进入时记录）。 */
  ActionKey currentHoldKey();

  /** 提交状态转换并设置新动作身份；阶段目标在随后 resolveStageTargetIfNeeded 建立。 */
  void enter(SystemState next, ActionKey holdKey);

  /** 回到按归属的 Idle，动作身份清 NONE（安全回收用）。 */
  void enterIdle();

  void setHeldPiece(HeldPiece piece);

  void clearHeldPiece();

  /** 标记动作完成：等所有动作键松开才接受新请求。 */
  void markActionCompleted();

  /** 成功确认归属后结束对应送料计时（防跨阶段误累计）。 */
  void resetMaterialFeed();
}
