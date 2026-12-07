// Algae 模式阶段转换：Y reef 取→POST_GET→REST；RT 地面取→GROUND→EXIT_GROUND→REST；A descore（无料起点）；
// 持 ALGAE_ARM 时 LT 准备→RB 得分→SCORE 松键回 REST 或清空回 IDLE。Descore 是持续清障，不计送料超时。
package frc.robot.subsystems.superstructure;

import frc.robot.subsystems.superstructure.SuperstructureState.AlgaeScoreTarget;
import frc.robot.subsystems.superstructure.SuperstructureState.SystemState;

/** Algae 阶段机：无状态，每周期读 StageContext 提交转换。 */
final class AlgaeStageMachine {
  void step(StageContext ctx) {
    switch (ctx.state()) {
      case ALGAE_IDLE -> handleAlgaeIdle(ctx);
      case ALGAE_PRE_GET -> handleAlgaePreGet(ctx);
      case ALGAE_GET -> handleAlgaeGet(ctx);
      case ALGAE_POST_GET -> handleAlgaePostGet(ctx);
      case ALGAE_REST -> handleAlgaeRest(ctx);
      case ALGAE_PRE_GROUND -> handleAlgaePreGround(ctx);
      case ALGAE_GROUND -> handleAlgaeGround(ctx);
      case ALGAE_EXIT_GROUND -> handleAlgaeExitGround(ctx);
      case ALGAE_DESCORE -> handleAlgaeDescore(ctx);
      case ALGAE_PRE_BARGE -> handleAlgaePreBarge(ctx);
      case ALGAE_SCORE_BARGE -> handleAlgaeScoreBarge(ctx);
      case ALGAE_PRE_PROCESSOR -> handleAlgaePreProcessor(ctx);
      case ALGAE_SCORE_PROCESSOR -> handleAlgaeScoreProcessor(ctx);
      default -> {}
    }
  }

  // Idle 入口：空载 RT/Y/A(Descore) 取料；持 ALGAE_ARM 时 LT 准备。actionCompleted 期间阻塞。
  private void handleAlgaeIdle(StageContext ctx) {
    SuperstructureInputs inputs = ctx.inputs();
    if (ctx.selection().blockedByActionCompleted(inputs)) {
      return;
    }
    HeldPiece held = ctx.selection().heldPiece();
    if (held == HeldPiece.NONE) {
      if (inputs.rt()) {
        ctx.enter(SystemState.ALGAE_PRE_GROUND, ActionKey.RT);
      } else if (inputs.y()) {
        ctx.enter(SystemState.ALGAE_PRE_GET, ActionKey.Y);
      } else if (inputs.a()) {
        ctx.enter(SystemState.ALGAE_DESCORE, ActionKey.A);
      }
      return;
    }
    if (held == HeldPiece.ALGAE_ARM && inputs.lt()) {
      if (ctx.selection().algaeScoreTarget() == AlgaeScoreTarget.PROCESSOR) {
        ctx.enter(SystemState.ALGAE_PRE_PROCESSOR, ActionKey.LT);
      } else {
        ctx.enter(SystemState.ALGAE_PRE_BARGE, ActionKey.LT);
      }
    }
  }

  // PRE_GET：Y 释放 → IDLE；stageReady → GET(Y)。
  private void handleAlgaePreGet(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.Y)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.ready()) {
      ctx.enter(SystemState.ALGAE_GET, ActionKey.Y);
    }
  }

  // GET：Y 释放且无料 → IDLE；arm.hasObject+观测有效 → ALGAE_ARM + POST_GET(Y)。
  private void handleAlgaeGet(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.Y) && !ctx.arm().hasObject()) {
      ctx.enterIdle();
      return;
    }
    if (ctx.arm().hasObject() && ctx.armObservationValid()) {
      ctx.setHeldPiece(HeldPiece.ALGAE_ARM);
      ctx.resetMaterialFeed();
      ctx.enter(SystemState.ALGAE_POST_GET, ActionKey.Y);
    }
  }

  // POST_GET：Y 沿原键；stageReady → REST + 动作完成。
  private void handleAlgaePostGet(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.Y)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.ready()) {
      ctx.markActionCompleted();
      ctx.enterIdle();
    }
  }

  // REST：归属 NONE → IDLE；持 ALGAE_ARM 时 LT 准备。actionCompleted 期间阻塞。
  private void handleAlgaeRest(StageContext ctx) {
    SuperstructureInputs inputs = ctx.inputs();
    if (ctx.selection().heldPiece() == HeldPiece.NONE) {
      ctx.enter(SystemState.ALGAE_IDLE, ActionKey.NONE);
      return;
    }
    if (ctx.selection().blockedByActionCompleted(inputs)) {
      return;
    }
    if (inputs.lt()) {
      if (ctx.selection().algaeScoreTarget() == AlgaeScoreTarget.PROCESSOR) {
        ctx.enter(SystemState.ALGAE_PRE_PROCESSOR, ActionKey.LT);
      } else {
        ctx.enter(SystemState.ALGAE_PRE_BARGE, ActionKey.LT);
      }
    }
  }

  // PRE_GROUND：RT 释放 → IDLE；intake.isDownAndStable → GROUND(RT)。
  private void handleAlgaePreGround(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.RT)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.intake().isDownAndStable()) {
      ctx.enter(SystemState.ALGAE_GROUND, ActionKey.RT);
    }
  }

  // GROUND：RT 释放 → EXIT_GROUND；arm.hasObject+观测有效 → ALGAE_ARM + EXIT_GROUND(RT)。
  private void handleAlgaeGround(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.RT) || ctx.arm().hasObject()) {
      if (ctx.arm().hasObject() && ctx.armObservationValid()) {
        ctx.setHeldPiece(HeldPiece.ALGAE_ARM);
        ctx.resetMaterialFeed();
      }
      ctx.enter(SystemState.ALGAE_EXIT_GROUND, ActionKey.RT);
    }
  }

  // EXIT_GROUND：RT 沿原键；stageReady → REST + 动作完成。
  private void handleAlgaeExitGround(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.RT)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.ready()) {
      ctx.markActionCompleted();
      ctx.enterIdle();
    }
  }

  // DESCORE（无料起点）：A 释放 → IDLE（持续清障，不计送料超时）。
  private void handleAlgaeDescore(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.A)) {
      ctx.enterIdle();
    }
  }

  // PRE_BARGE：LT 释放 → IDLE（REST）；stageReady + RB → SCORE_BARGE(RB)。
  private void handleAlgaePreBarge(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.LT)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.ready() && ctx.inputs().rb()) {
      ctx.enter(SystemState.ALGAE_SCORE_BARGE, ActionKey.RB);
    }
  }

  // SCORE_BARGE：RB 释放 → IDLE（REST，归属保留）；清空确认 → IDLE+完成（归属 NONE）。
  private void handleAlgaeScoreBarge(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.RB)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.clearingConfirmedArm()) {
      ctx.clearHeldPiece();
      ctx.markActionCompleted();
      ctx.enterIdle();
    }
  }

  // PRE_PROCESSOR：LT 释放 → IDLE（REST）；stageReady + RB → SCORE_PROCESSOR(RB)。
  private void handleAlgaePreProcessor(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.LT)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.ready() && ctx.inputs().rb()) {
      ctx.enter(SystemState.ALGAE_SCORE_PROCESSOR, ActionKey.RB);
    }
  }

  // SCORE_PROCESSOR：RB 释放 → IDLE（REST，归属保留）；清空确认 → IDLE+完成（归属 NONE）。
  private void handleAlgaeScoreProcessor(StageContext ctx) {
    if (!ActionKey.isHeld(ctx.inputs(), ActionKey.RB)) {
      ctx.enterIdle();
      return;
    }
    if (ctx.clearingConfirmedArm()) {
      ctx.clearHeldPiece();
      ctx.markActionCompleted();
      ctx.enterIdle();
    }
  }
}
