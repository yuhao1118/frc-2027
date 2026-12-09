// 选择与请求解析：mode/side/level/target + HeldPiece + pending（Dpad 动作中改选先回收再提交）。
// Dpad 在 Idle 立即改选并要求重建阶段目标；动作中排队 pending，回到 Idle 时提交。
// 动作完成后等旧动作键松开才接受新动作；X 改 mode 保留归属；Back 切侧在 SIDE_CHANGE 的 Up 处提交。
package frc.robot.subsystems.superstructure;

import frc.robot.subsystems.superstructure.SuperstructureState.AlgaePickupHeight;
import frc.robot.subsystems.superstructure.SuperstructureState.AlgaeScoreTarget;
import frc.robot.subsystems.superstructure.SuperstructureState.ArmSide;
import frc.robot.subsystems.superstructure.SuperstructureState.CoralLevel;
import frc.robot.subsystems.superstructure.SuperstructureState.Mode;
import frc.robot.subsystems.superstructure.SuperstructureState.SystemState;

/** 选择状态 + 持料 + pending：唯一持有 mode/side/level/target + HeldPiece。 */
final class SelectionState {
  /** Dpad 处理结果：NONE 无变化；IDLE_CHANGED Idle 即时改选需重建目标；PENDING_CANCEL 动作中改不同目标需安全回收。 */
  enum DpadResult {
    NONE,
    IDLE_CHANGED,
    PENDING_CANCEL
  }

  private Mode mode = Mode.CORAL;
  private ArmSide side = ArmSide.LEFT;
  private CoralLevel coralLevel = CoralLevel.L4;
  private AlgaePickupHeight algaePickupHeight = AlgaePickupHeight.HIGH;
  private AlgaeScoreTarget algaeScoreTarget = AlgaeScoreTarget.BARGE;
  private HeldPiece heldPiece = HeldPiece.NONE;

  // 待提交选择：X 改 mode（动作中先回收再提交）；Dpad 动作中改选同样先回收再提交。
  private Mode pendingMode = null;
  private CoralLevel pendingCoralLevel = null;
  private AlgaePickupHeight pendingAlgaePickupHeight = null;
  private AlgaeScoreTarget pendingAlgaeScoreTarget = null;

  // 动作完成标记：完成后等所有动作键松开才接受新动作（防持 LT 时刚回收又立即展开）。
  private boolean actionCompleted;

  /** 手动侧覆盖：SIDE_CHANGE 完成后置 true，下次 reef-aware 得分动作启动时消费一次（置 false）。 */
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

  /** X 边沿：切 mode（Idle 时立即提交，动作中走 pending→回收→提交）。 */
  void requestModeToggle(boolean isIdle) {
    if (mode == Mode.CORAL) {
      pendingMode = Mode.ALGAE;
    } else {
      pendingMode = Mode.CORAL;
    }
    if (isIdle) {
      commitPendingMode();
    }
  }

  /** Back 边沿：切侧（SIDE_CHANGE 阶段在 Up 处提交）。提交时置手动覆盖标志。 */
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

  void commitPendingMode() {
    if (pendingMode != null) {
      mode = pendingMode;
      pendingMode = null;
    }
  }

  /** 提交所有 pending 选择（回到 Idle 时调用）。 */
  void commitPendingSelection() {
    commitPendingMode();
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

  /** 动作完成：标记需要等键松开才接受新动作。不清除手动侧覆盖（由消费或 resetToIdle 清除）。 */
  void markActionCompleted() {
    actionCompleted = true;
  }

  /** 键全松后清除完成标记，允许新请求。 */
  void clearActionCompletedIfKeysReleased(SuperstructureInputs inputs) {
    if (actionCompleted && !anyActionKeyHeld(inputs)) {
      actionCompleted = false;
    }
  }

  boolean isActionCompleted() {
    return actionCompleted;
  }

  /** 动作完成时阻塞新动作：等所有动作键松开才清标记，期间不接受新请求。 */
  boolean blockedByActionCompleted(SuperstructureInputs inputs) {
    if (!actionCompleted) {
      return false;
    }
    if (anyActionKeyHeld(inputs)) {
      return true;
    }
    actionCompleted = false;
    return false;
  }

  /**
   * Dpad 改选择：Idle 立即改并要求重建阶段目标；动作中选不同目标→排队 pending 并要求安全回收（CANCEL），相同选择不触发回收。
   *
   * @return DpadResult：IDLE_CHANGED 表示 Idle 中改了选择，调用方应重建阶段目标；PENDING_CANCEL 表示动作中改不同目标需 CANCEL；NONE
   *     无变化。
   */
  DpadResult handleDpad(SuperstructureInputs inputs, boolean isIdle) {
    if (mode == Mode.CORAL) {
      if (inputs.dpadUp()) {
        return setOrPendingCoral(CoralLevel.L4, isIdle);
      }
      if (inputs.dpadLeft()) {
        return setOrPendingCoral(CoralLevel.L3, isIdle);
      }
      if (inputs.dpadDown()) {
        return setOrPendingCoral(CoralLevel.L2, isIdle);
      }
      if (inputs.dpadRight()) {
        return setOrPendingCoral(CoralLevel.L1, isIdle);
      }
    } else {
      if (inputs.dpadUp()) {
        return setOrPendingAlgaeHeight(AlgaePickupHeight.HIGH, isIdle);
      }
      if (inputs.dpadDown()) {
        return setOrPendingAlgaeHeight(AlgaePickupHeight.LOW, isIdle);
      }
      if (inputs.dpadLeft()) {
        return setOrPendingAlgaeTarget(AlgaeScoreTarget.PROCESSOR, isIdle);
      }
      if (inputs.dpadRight()) {
        return setOrPendingAlgaeTarget(AlgaeScoreTarget.BARGE, isIdle);
      }
    }
    return DpadResult.NONE;
  }

  // Idle：改不同目标→IDLE_CHANGED，相同→NONE。动作中：改不同目标→排队 pending + PENDING_CANCEL，相同→NONE（不回收）。
  private DpadResult setOrPendingCoral(CoralLevel level, boolean isIdle) {
    if (isIdle) {
      if (coralLevel != level) {
        coralLevel = level;
        return DpadResult.IDLE_CHANGED;
      }
      return DpadResult.NONE;
    }
    if (coralLevel == level) {
      return DpadResult.NONE;
    }
    pendingCoralLevel = level;
    return DpadResult.PENDING_CANCEL;
  }

  private DpadResult setOrPendingAlgaeHeight(AlgaePickupHeight height, boolean isIdle) {
    if (isIdle) {
      if (algaePickupHeight != height) {
        algaePickupHeight = height;
        return DpadResult.IDLE_CHANGED;
      }
      return DpadResult.NONE;
    }
    if (algaePickupHeight == height) {
      return DpadResult.NONE;
    }
    pendingAlgaePickupHeight = height;
    return DpadResult.PENDING_CANCEL;
  }

  private DpadResult setOrPendingAlgaeTarget(AlgaeScoreTarget target, boolean isIdle) {
    if (isIdle) {
      if (algaeScoreTarget != target) {
        algaeScoreTarget = target;
        return DpadResult.IDLE_CHANGED;
      }
      return DpadResult.NONE;
    }
    if (algaeScoreTarget == target) {
      return DpadResult.NONE;
    }
    pendingAlgaeScoreTarget = target;
    return DpadResult.PENDING_CANCEL;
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

  /** 重置到 Idle（stopAll/恢复用）：清 pending 与完成标记，保留 mode/side/level/target 与归属。 */
  void resetToIdle() {
    pendingMode = null;
    pendingCoralLevel = null;
    pendingAlgaePickupHeight = null;
    pendingAlgaeScoreTarget = null;
    actionCompleted = false;
    manualSideOverride = false;
  }

  private static boolean anyActionKeyHeld(SuperstructureInputs inputs) {
    return inputs.lt() || inputs.rb() || inputs.rt() || inputs.a() || inputs.y();
  }

  static boolean allKeysReleased(SuperstructureInputs inputs) {
    return !inputs.lt()
        && !inputs.rb()
        && !inputs.rt()
        && !inputs.a()
        && !inputs.b()
        && !inputs.x()
        && !inputs.y()
        && !inputs.back();
  }

  static boolean anyRequest(SuperstructureInputs inputs) {
    return inputs.lt()
        || inputs.rb()
        || inputs.rt()
        || inputs.a()
        || inputs.b()
        || inputs.x()
        || inputs.y()
        || inputs.back();
  }

  static boolean isIdleState(SystemState state) {
    return state == SystemState.CORAL_IDLE
        || state == SystemState.ALGAE_IDLE
        || state == SystemState.ALGAE_REST;
  }
}
