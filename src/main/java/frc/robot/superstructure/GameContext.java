// 赛题上下文：长期保存驾驶员的选择（模式、Coral 档位、Algae 高度与目标、手臂侧）和持料归属。
// 请求只排队：等待请求的状态当周期提交；动作中先安全回收，回收完成时提交。
package frc.robot.superstructure;

import frc.robot.subsystems.arm.Arm;
import frc.robot.superstructure.SuperstructureState.SystemState;

/** 赛题上下文：选择、持料归属和排队的请求。 */
public final class GameContext {
  /** 操作模式。 */
  public enum Mode {
    CORAL,
    ALGAE
  }

  /** 手臂侧别（与 Arm.Side 同义）。 */
  public enum ArmSide {
    LEFT,
    RIGHT;

    public Arm.Side toArmSide() {
      if (this == LEFT) {
        return Arm.Side.LEFT;
      }
      return Arm.Side.RIGHT;
    }
  }

  /** Coral 得分高度。 */
  public enum CoralLevel {
    L1,
    L2,
    L3,
    L4
  }

  /** Algae 取料高度（手选）。 */
  public enum AlgaePickupHeight {
    LOW,
    HIGH
  }

  /** Algae 得分目标。 */
  public enum AlgaeScoreTarget {
    BARGE,
    PROCESSOR
  }

  /** 方向键请求的方向。 */
  public enum Dpad {
    UP,
    DOWN,
    LEFT,
    RIGHT
  }

  /** 持料归属：保存最后一次确认的结果，与实时的物料检测分开。确认物料变化时更新，切换模式时保留。 */
  public enum HeldPiece {
    NONE,
    CORAL_ARM,
    CORAL_INTAKE,
    ALGAE_ARM
  }

  private Mode mode = Mode.CORAL;
  private ArmSide side = ArmSide.LEFT;
  private CoralLevel coralLevel = CoralLevel.L4;
  private AlgaePickupHeight algaePickupHeight = AlgaePickupHeight.HIGH;
  private AlgaeScoreTarget algaeScoreTarget = AlgaeScoreTarget.BARGE;
  private HeldPiece heldPiece = HeldPiece.NONE;

  // 待提交的选择：X 改模式、方向键改选择。与当前选择不同才排队，等待请求的状态提交。
  private Mode pendingMode;
  private CoralLevel pendingCoralLevel;
  private AlgaePickupHeight pendingAlgaePickupHeight;
  private AlgaeScoreTarget pendingAlgaeScoreTarget;

  // 动作完成标记：动作完成后等所有动作键松开才接受新动作，防止一直按住 LT 时刚回收又立即展开。
  private boolean actionCompleted;

  // 手动侧的覆盖：Back 切侧完成后置 true，下一次按 reef 自动选侧的得分动作消费一次。
  private boolean manualSideOverride;

  public Mode mode() {
    return mode;
  }

  public ArmSide side() {
    return side;
  }

  public CoralLevel coralLevel() {
    return coralLevel;
  }

  public AlgaePickupHeight algaePickupHeight() {
    return algaePickupHeight;
  }

  public AlgaeScoreTarget algaeScoreTarget() {
    return algaeScoreTarget;
  }

  public HeldPiece heldPiece() {
    return heldPiece;
  }

  // ===== 请求：只排队 =====

  /** X 请求：切换模式，保留持料归属。 */
  void requestModeToggle() {
    if (mode == Mode.CORAL) {
      pendingMode = Mode.ALGAE;
    } else {
      pendingMode = Mode.CORAL;
    }
  }

  /** 方向键请求：Coral 模式选 L1 到 L4，Algae 模式选取料高度或得分目标。 */
  void requestDpad(Dpad direction) {
    if (mode == Mode.CORAL) {
      requestCoralLevel(direction);
    } else {
      requestAlgaeSelection(direction);
    }
  }

  // 方向键在 Coral 模式下对应的档位：上 L4、左 L3、下 L2、右 L1。
  private void requestCoralLevel(Dpad direction) {
    CoralLevel requested =
        switch (direction) {
          case UP -> CoralLevel.L4;
          case LEFT -> CoralLevel.L3;
          case DOWN -> CoralLevel.L2;
          case RIGHT -> CoralLevel.L1;
        };
    if (coralLevel != requested) {
      pendingCoralLevel = requested;
    }
  }

  private void requestAlgaeSelection(Dpad direction) {
    switch (direction) {
      case UP -> requestAlgaeHeight(AlgaePickupHeight.HIGH);
      case DOWN -> requestAlgaeHeight(AlgaePickupHeight.LOW);
      case LEFT -> requestAlgaeTarget(AlgaeScoreTarget.PROCESSOR);
      case RIGHT -> requestAlgaeTarget(AlgaeScoreTarget.BARGE);
    }
  }

  private void requestAlgaeHeight(AlgaePickupHeight height) {
    if (algaePickupHeight != height) {
      pendingAlgaePickupHeight = height;
    }
  }

  private void requestAlgaeTarget(AlgaeScoreTarget target) {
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

  /** 提交所有排队的请求。等待请求的状态和取消回收完成时调用。 */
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

  /** 丢弃排队的请求：停止状态不响应 X 和方向键。 */
  void discardPendingSelection() {
    pendingMode = null;
    pendingCoralLevel = null;
    pendingAlgaePickupHeight = null;
    pendingAlgaeScoreTarget = null;
  }

  // ===== 动作完成标记 =====

  /** 动作以完成方式结束后标记：需要等动作键松开才接受新动作。 */
  void markActionCompleted() {
    actionCompleted = true;
  }

  /** 动作键全部松开后清除完成标记，允许新请求。 */
  void clearActionCompletedIfKeysReleased(boolean anyActionKeyHeld) {
    if (actionCompleted && !anyActionKeyHeld) {
      actionCompleted = false;
    }
  }

  boolean isActionCompleted() {
    return actionCompleted;
  }

  // ===== 手臂侧 =====

  /** Back 切侧：抬到竖直时提交新的一侧。提交后置手动覆盖。 */
  void commitSide(ArmSide newSide) {
    side = newSide;
    manualSideOverride = true;
  }

  /** 按 reef 自动选侧：只改侧，不置手动覆盖。 */
  void setSideAuto(ArmSide newSide) {
    side = newSide;
  }

  boolean manualSideOverride() {
    return manualSideOverride;
  }

  /** 消费手动覆盖：按 reef 选侧的得分动作启动时调用一次，返回是否有覆盖并清除标志。 */
  boolean consumeManualSideOverride() {
    boolean hadOverride = manualSideOverride;
    manualSideOverride = false;
    return hadOverride;
  }

  // ===== 持料归属 =====

  void setHeldPiece(HeldPiece piece) {
    heldPiece = piece;
  }

  void clearHeldPiece() {
    heldPiece = HeldPiece.NONE;
  }

  /** 等待请求的状态按归属选择：持 Algae 时是带着 Algae 的待机，持 Coral 时是 Coral 的空闲；空载时看当前模式。 */
  SystemState idleState() {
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

  /** 根图被取消时重置：丢弃请求和完成标记，保留选择与持料归属。 */
  void resetToIdle() {
    discardPendingSelection();
    actionCompleted = false;
    manualSideOverride = false;
  }
}
