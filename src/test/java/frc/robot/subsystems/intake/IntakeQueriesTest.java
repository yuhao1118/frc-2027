// intake 对上层流程的查询：到位、运动超时，以及物料三项查询（持有、离开、送料超时）。
// 用假时钟推进时间，IO 用测试替身直接设置位置、速度和对射传感器。
package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.support.FakeIntakeIO;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class IntakeQueriesTest {
  private static final double LOOP_SECONDS = 0.02;

  private double now;
  private FakeIntakeIO io;
  private Intake intake;

  @BeforeEach
  void setUp() {
    io = new FakeIntakeIO();
    intake = new Intake(io, IntakeConfig.combatA(), () -> now, () -> true);
    intake.startMotion();
  }

  // 一个控制周期，顺序与机器人周期一致：时间前进 20 ms，先读输入，再写入目标，最后推进计时。
  private void tick(Intake.RollerState roller) {
    now += LOOP_SECONDS;
    io.velocityRadS = 0.0;
    intake.readInputs();
    intake.applyGoal(Intake.PivotState.UP, 0.0, roller);
    intake.tickMaterial();
    intake.tickMotion(false);
  }

  private void runRoller(Intake.RollerState roller, int cycles) {
    for (int i = 0; i < cycles; i++) {
      tick(roller);
    }
  }

  @Test
  void atTargetNeedsSettleTimeAndMotionTimesOutAfterTwoSeconds() {
    io.positionRad = 0.1;
    for (int i = 0; i < 8; i++) {
      tick(Intake.RollerState.OFF);
      assertFalse(intake.atTarget(0.0));
    }
    tick(Intake.RollerState.OFF);
    assertTrue(intake.atTarget(0.0));

    io.positionRad = 2.0;
    runRoller(Intake.RollerState.OFF, 150);
    assertTrue(intake.motionTimedOut(0.0), "可运动 3 秒仍未到位，超过 2 秒时限");
  }

  @Test
  void hasPieceNeedsBlockedSensorWhileRollerFedLastCycle() {
    // linebreak=false 表示对射被挡住，有料。
    io.linebreak = false;
    runRoller(Intake.RollerState.IN, 1);
    assertTrue(intake.hasPiece());
    // 滚筒停转后观测无效，不能确认有料。
    tick(Intake.RollerState.OFF);
    assertFalse(intake.hasPiece());
  }

  @Test
  void pieceClearedOnlyWhileScoringWithClearSensor() {
    io.linebreak = false;
    runRoller(Intake.RollerState.TROUGH_OUT, 1);
    assertFalse(intake.pieceCleared(), "传感器仍被挡住");
    io.linebreak = true;
    tick(Intake.RollerState.TROUGH_OUT);
    assertTrue(intake.pieceCleared());
    // 不是吐料时即使传感器通光也不算离开。
    tick(Intake.RollerState.IN);
    assertFalse(intake.pieceCleared());
  }

  @Test
  void feedingForTwoSecondsTimesOutAndTimerEndsWithFeeding() {
    runRoller(Intake.RollerState.IN, 50);
    assertFalse(intake.feedTimedOut(), "送料 1 秒");
    runRoller(Intake.RollerState.IN, 60);
    assertTrue(intake.feedTimedOut(), "送料 2.2 秒，物料状态没有变化");
    tick(Intake.RollerState.OFF);
    assertFalse(intake.feedTimedOut(), "停止送料后计时结束");
  }
}
