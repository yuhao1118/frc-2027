// Coral 模式阶段转换：按 ActionKey 判保持/释放，按直接按钮判触发，按 ObservationValid+hasObject/hasCoral
// 确认归属。RT 地面摄入→PRE_HANDOFF→HANDOFF 沿 RT；Y 源站摄入→PRE_TRANSFER→HANDOFF 沿 Y；
// CORAL_INTAKE 松 RT 后新 LT 续转运沿 LT；L1 LT 准备 + RB 吐料；得分链 LT 准备→RB 得分→AFTER 松键安全回收。
package frc.robot.subsystems.superstructure;

import frc.robot.subsystems.superstructure.SuperstructureState.CoralLevel;
import frc.robot.subsystems.superstructure.SuperstructureState.SystemState;

/** Coral 阶段机：无状态，每周期读 StageContext 提交转换。 */
final class CoralStageMachine {
  void step(StageContext ctx) {
    switch (ctx.state()) {
      case CORAL_IDLE -> handleCoralIdle(ctx);
      case CORAL_GROUND_INTAKE -> handleGroundIntake(ctx);
      case CORAL_PRE_HANDOFF -> handlePreHandoff(ctx);
      case CORAL_HANDOFF -> handleHandoff(ctx);
      case CORAL_ARM_SOURCE -> handleArmSource(ctx);
      case CORAL_SOURCE_INTAKE -> handleSourceIntake(ctx);
      case CORAL_PRE_TRANSFER -> handlePreTransfer(ctx);
      case CORAL_REVERSE_HANDOFF -> handleReverseHandoff(ctx);
      case CORAL_PRE_TROUGH -> handlePreTrough(ctx);
      case CORAL_TROUGH -> handleTrough(ctx);
      case CORAL_PREPARE_SCORE -> handlePrepareScore(ctx);
      case CORAL_START_SCORE -> handleStartScore(ctx);
      case CORAL_PLACE_SCORE -> handlePlaceScore(ctx);
      case CORAL_AFTER_SCORE -> handleAfterScore(ctx);
      default -> {}
    }
  }

  // Idle 入口：按归属与按钮启动动作；actionCompleted 期间阻塞新请求。
  private void handleCoralIdle(StageContext ctx) {
    SuperstructureInputs inputs = ctx.inputs();
    if (ctx.selection().blockedByActionCompleted(inputs)) {
      return;
    }
    HeldPiece held = ctx.selection().heldPiece();
    // 空载：RT/A/Y 取料。
    if (held == HeldPiece.NONE) {
      if (inputs.rt()) {
        ctx.enter(SystemState.CORAL_GROUND_INTAKE, ActionKey.RT);
      } else if (inputs.a()) {
        ctx.enter(SystemState.CORAL_ARM_SOURCE, ActionKey.A);
      } else if (inputs.y()) {
        ctx.enter(SystemState.CORAL_SOURCE_INTAKE, ActionKey.Y);
      }
      return;
    }
    // 持 CORAL_INTAKE：LT 续转运（L2/L3/L4）或 L1 直接 PRE_TROUGH。
    if (held == HeldPiece.CORAL_INTAKE) {
      if (inputs.lt()) {
        if (ctx.selection().coralLevel() == CoralLevel.L1) {
          ctx.enter(SystemState.CORAL_PRE_TROUGH, ActionKey.LT);
        } else {
          ctx.enter(SystemState.CORAL_PRE_TRANSFER, ActionKey.LT);
        }
      }
      return;
    }
    // 持 CORAL_ARM：LT 准备（L2/L3/L4）或 L1 反转转运；RB 得分由 PREPARE 阶段处理。
    if (held == HeldPiece.CORAL_ARM) {
      if (inputs.lt()) {
        if (ctx.selection().coralLevel() == CoralLevel.L1) {
          ctx.enter(SystemState.CORAL_REVERSE_HANDOFF, ActionKey.LT);
        } else {
          ctx.enter(SystemState.CORAL_PREPARE_SCORE, ActionKey.LT);
        }
      }
    }
  }

  // GROUND_INTAKE：RT 释放 → IDLE（停止送料）；hasCoral+观测有效 → CORAL_INTAKE + PRE_HANDOFF(RT)。
  private void handleGroundIntake(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.RT)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.intake().hasCoral() && ctx.intake().isDownAndStable() && ctx.intakeObservationValid()) {
      ctx.setHeldPiece(HeldPiece.CORAL_INTAKE);
      ctx.resetMaterialFeed();
      ctx.enter(SystemState.CORAL_PRE_HANDOFF, ActionKey.RT);
    }
  }

  // PRE_HANDOFF（地面摄入链）：RT 释放 → IDLE；stageReady → HANDOFF(RT)。
  private void handlePreHandoff(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.RT)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.ready()) {
      ctx.enter(SystemState.CORAL_HANDOFF, ActionKey.RT);
    }
  }

  // HANDOFF：holdKey（RT/Y/LT）释放 → IDLE；stageReady + arm.hasObject+观测有效 → CORAL_ARM；LT 续 →
  // PREPARE_SCORE，否则 IDLE+完成。需该阶段真正到位再确认转运。
  private void handleHandoff(StageContext ctx) {
    SuperstructureInputs inputs = ctx.inputs();
    if (!ActionKey.isHeld(inputs, ctx.currentHoldKey())) {
      ctx.enterIdle();
      return;
    }
    if (ctx.ready() && ctx.arm().hasObject() && ctx.armObservationValid()) {
      ctx.setHeldPiece(HeldPiece.CORAL_ARM);
      ctx.resetMaterialFeed();
      if (inputs.lt() && ctx.selection().coralLevel() != CoralLevel.L1) {
        ctx.enter(SystemState.CORAL_PREPARE_SCORE, ActionKey.LT);
      } else {
        ctx.markActionCompleted();
        ctx.enterIdle();
      }
    }
  }

  // ARM_SOURCE：A 释放 → IDLE；arm.hasObject+观测有效 → CORAL_ARM + IDLE+完成。
  private void handleArmSource(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.A)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.arm().hasObject() && ctx.armObservationValid()) {
      ctx.setHeldPiece(HeldPiece.CORAL_ARM);
      ctx.resetMaterialFeed();
      ctx.markActionCompleted();
      ctx.enterIdle();
    }
  }

  // SOURCE_INTAKE：Y 释放 → IDLE；hasCoral+观测有效 → CORAL_INTAKE + PRE_TRANSFER(Y 沿原键)。
  private void handleSourceIntake(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.Y)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.intake().hasCoral() && ctx.intakeObservationValid()) {
      ctx.setHeldPiece(HeldPiece.CORAL_INTAKE);
      ctx.resetMaterialFeed();
      ctx.enter(SystemState.CORAL_PRE_TRANSFER, ActionKey.Y);
    }
  }

  // PRE_TRANSFER：holdKey（Y 源站或 LT 续转运）释放 → IDLE；stageReady → HANDOFF(沿原 holdKey)。
  private void handlePreTransfer(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ctx.currentHoldKey())) {
      ctx.enterIdle();
      return;
    }
    if (ctx.ready()) {
      ctx.enter(SystemState.CORAL_HANDOFF, ctx.currentHoldKey());
    }
  }

  // REVERSE_HANDOFF（L1）：LT 释放 → IDLE；intake.hasCoral+观测有效 → CORAL_INTAKE + PRE_TROUGH(LT)。
  private void handleReverseHandoff(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.LT)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.intake().hasCoral() && ctx.intakeObservationValid()) {
      ctx.setHeldPiece(HeldPiece.CORAL_INTAKE);
      ctx.resetMaterialFeed();
      ctx.enter(SystemState.CORAL_PRE_TROUGH, ActionKey.LT);
    }
  }

  // PRE_TROUGH（L1）：LT 释放 → IDLE；stageReady + RB → TROUGH(RB)。
  private void handlePreTrough(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.LT)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.ready() && ctx.inputs().rb()) {
      ctx.enter(SystemState.CORAL_TROUGH, ActionKey.RB);
    }
  }

  // TROUGH（L1 吐料）：RB 释放 → IDLE（停止送料，归属保留）；清空确认 → IDLE+完成。
  private void handleTrough(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.RB)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.clearingConfirmedIntake()) {
      ctx.clearHeldPiece();
      ctx.markActionCompleted();
      ctx.enterIdle();
    }
  }

  // PREPARE_SCORE：LT 释放 → IDLE；stageReady + RB → START_SCORE(RB)。
  private void handlePrepareScore(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.LT)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.ready() && ctx.inputs().rb()) {
      ctx.enter(SystemState.CORAL_START_SCORE, ActionKey.RB);
    }
  }

  // START_SCORE：RB 释放 → IDLE；stageReady → PLACE_SCORE(RB)。
  private void handleStartScore(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.RB)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.ready()) {
      ctx.enter(SystemState.CORAL_PLACE_SCORE, ActionKey.RB);
    }
  }

  // PLACE_SCORE：RB 释放 → IDLE；下压到位后即可清料（不等退远/AFTER）。
  // L2/L3 需安全放置距离才放行 After；合法等待不算运动超时。L4/L1 无此门。
  private void handlePlaceScore(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.RB)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.ready()) {
      if (ctx.clearingConfirmedArm()) {
        ctx.clearHeldPiece();
        ctx.resetMaterialFeed();
      }
      var level = ctx.selection().coralLevel();
      if ((level == CoralLevel.L2 || level == CoralLevel.L3) && !ctx.atSafePlacementDistance()) {
        return;
      }
      ctx.enter(SystemState.CORAL_AFTER_SCORE, ActionKey.RB);
    }
  }

  // AFTER_SCORE：RB 释放 → IDLE（停止送料安全回收，归属保留）。
  // 持料时立即出料（不等回收到位）；清空后保留在 AFTER 等 ready 才结束。
  private void handleAfterScore(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.RB)) {
      ctx.enterIdle();
      return;
    }
    // AFTER 中清料（PLACE 未清空时在此清）。
    if (ctx.clearingConfirmedArm()) {
      ctx.clearHeldPiece();
      ctx.resetMaterialFeed();
    }
    // 已清空后等三轴回收到位才结束。
    if (ctx.selection().heldPiece() == HeldPiece.NONE && ctx.ready()) {
      ctx.markActionCompleted();
      ctx.enterIdle();
    }
  }
}
