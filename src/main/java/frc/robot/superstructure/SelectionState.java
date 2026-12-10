// 选择与请求：mode/side/level/target + HeldPiece + pending。
// 请求只排队：Idle 状态当周期提交，动作中先安全回收（CANCEL），回收完成时提交。
// 动作完成后等旧动作键松开才接受新动作；X 改 mode 保留归属；Back 切侧在 SIDE_CHANGE 的竖直位置提交。
package frc.robot.superstructure;

import frc.robot.superstructure.SuperstructureState.AlgaePickupHeight;
import frc.robot.superstructure.SuperstructureState.AlgaeScoreTarget;
import frc.robot.superstructure.SuperstructureState.ArmSide;
import frc.robot.superstructure.SuperstructureState.CoralLevel;
import frc.robot.superstructure.SuperstructureState.Mode;
import frc.robot.superstructure.SuperstructureState.SystemState;

/** 选择状态 + 持料 + pending：唯一持有 mode/side/level/target + HeldPiece。 */
final class SelectionState {
  private Mode mode = Mode.CORAL;
  private ArmSide side = ArmSide.LEFT;
  private CoralLevel coralLevel = CoralLevel.L4;
  private AlgaePickupHeight algaePickupHeight = AlgaePickupHeight.HIGH;
  private AlgaeScoreTarget algaeScoreTarget = AlgaeScoreTarget.BARGE;
  private HeldPiece heldPiece = HeldPiece.NONE;

  // 待提交选择：X 改 mode、方向键改选择。与当前选择不同才排队，Idle 提交，动作中回收后提交。
  private Mode pendingMode = null;
  private CoralLevel pendingCoralLevel = null;
  private AlgaePickupHeight pendingAlgaePickupHeight = null;
  private AlgaeScoreTarget pendingAlgaeScoreTarget = null;

  // 动作完成标记：完成后等所有动作键松开才接受新动作（防持 LT 时刚回收又立即展开）。
  private boolean actionCompleted;

  // 手动侧覆盖：SIDE_CHANGE 完成后置 true，下次 reef-aware 得分动作启动时消费一次（置 false）。
  private boolean manualSideOverride;

  Mode mode() {
    return mode;
  }

  ArmSide side() {
    return side;
  }

  CoralLevel coralLevel() {
    return coralLevel;
  }

  AlgaePickupHeight algaePickupHeight() {
    return algaePickupHeight;
  }

  AlgaeScoreTarget algaeScoreTarget() {
    return algaeScoreTarget;
  }

  HeldPiece heldPiece() {
    return heldPiece;
  }

  void setHeldPiece(HeldPiece piece) {
    heldPiece = piece;
  }

  void clearHeldPiece() {
    heldPiece = HeldPiece.NONE;
  }

  /** X 请求：排队切换 mode，保留归属。 */
  void requestModeToggle() {
    if (mode == Mode.CORAL) {
      pendingMode = Mode.ALGAE;
    } else {
      pendingMode = Mode.CORAL;
    }
  }

  /** 方向键请求：Coral 选档位。与当前档位不同才排队。 */
  void requestCoralLevel(CoralLevel level) {
    if (coralLevel != level) {
      pendingCoralLevel = level;
    }
  }

  /** 方向键请求：Algae 选取料高度。与当前选择不同才排队。 */
  void requestAlgaeHeight(AlgaePickupHeight height) {
    if (algaePickupHeight != height) {
      pendingAlgaePickupHeight = height;
    }
  }

  /** 方向键请求：Algae 选得分目标。与当前选择不同才排队。 */
  void requestAlgaeTarget(AlgaeScoreTarget target) {
    if (algaeScoreTarget != target) {
      pendingAlgaeScoreTarget = target;
    }
  }

  /** 是否有未提交的请求：动作中出现时先安全回收再提交。 */
  boolean hasPendingSelection() {
    return pendingMode != null
        || pendingCoralLevel != null
        || pendingAlgaePickupHeight != null
        || pendingAlgaeScoreTarget != null;
  }

  /** Back 切侧：切到竖直位置时提交。提交时置手动覆盖标志。 */
  void commitSide(ArmSide newSide) {
    side = newSide;
    manualSideOverride = true;
  }

  /** reef 自动选侧：只改 side，不置手动覆盖（自动选择不是手动覆盖）。 */
  void setSideAuto(ArmSide newSide) {
    side = newSide;
  }

  /** 手动侧覆盖：True 表示下次 reef-aware 得分动作用手动侧而非自动选。 */
  boolean manualSideOverride() {
    return manualSideOverride;
  }

  /** 消费手动侧覆盖：reef-aware 得分动作启动时调用一次，返回是否有覆盖并清除标志。 */
  boolean consumeManualSideOverride() {
    boolean had = manualSideOverride;
    manualSideOverride = false;
    return had;
  }

  /** 提交所有 pending 选择（Idle 状态与取消回收完成时调用）。 */
  void commitPendingSelection() {
    if (pendingMode != null) {
      mode = pendingMode;
      pendingMode = null;
    }
    if (pendingCoralLevel != null) {
      coralLevel = pendingCoralLevel;
      pendingCoralLevel = null;
    }
    if (pendingAlgaePickupHeight != null) {
      algaePickupHeight = pendingAlgaePickupHeight;
      pendingAlgaePickupHeight = null;
    }
    if (pendingAlgaeScoreTarget != null) {
      algaeScoreTarget = pendingAlgaeScoreTarget;
      pendingAlgaeScoreTarget = null;
    }
  }

  /** 丢弃未提交的请求（停止状态不响应请求）。 */
  void discardPendingSelection() {
    pendingMode = null;
    pendingCoralLevel = null;
    pendingAlgaePickupHeight = null;
    pendingAlgaeScoreTarget = null;
  }

  /** 动作完成：标记需要等键松开才接受新动作。不清除手动侧覆盖（由消费或 resetToIdle 清除）。 */
  void markActionCompleted() {
    actionCompleted = true;
  }

  /** 键全松后清除完成标记，允许新请求。 */
  void clearActionCompletedIfKeysReleased(boolean anyActionKeyHeld) {
    if (actionCompleted && !anyActionKeyHeld) {
      actionCompleted = false;
    }
  }

  boolean isActionCompleted() {
    return actionCompleted;
  }

  /** Idle 姿态按归属：ALGAE_ARM→ALGAE_REST，CORAL_ARM/CORAL_INTAKE→CORAL_IDLE，NONE→当前Mode空载Idle。 */
  SystemState idleForHeldPiece() {
    if (heldPiece == HeldPiece.ALGAE_ARM) {
      return SystemState.ALGAE_REST;
    }
    if (heldPiece == HeldPiece.CORAL_ARM || heldPiece == HeldPiece.CORAL_INTAKE) {
      return SystemState.CORAL_IDLE;
    }
    if (mode == Mode.CORAL) {
      return SystemState.CORAL_IDLE;
    }
    return SystemState.ALGAE_IDLE;
  }

  /** 重置到 Idle（根图被取消时）：清 pending 与完成标记，保留 mode/side/level/target 与归属。 */
  void resetToIdle() {
    discardPendingSelection();
    actionCompleted = false;
    manualSideOverride = false;
  }

  static boolean isIdleState(SystemState state) {
    return state == SystemState.CORAL_IDLE
        || state == SystemState.ALGAE_IDLE
        || state == SystemState.ALGAE_REST;
  }
}
