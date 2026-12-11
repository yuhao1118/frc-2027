// 手臂对上层流程的查询：到位、运动超时，以及物料三项查询（持有、离开、送料超时）。
// 用假时钟推进时间，IO 用测试替身直接设置位置、速度和滚筒电流。
package frc.robot.subsystems.arm;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.support.FakeArmIO;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class ArmQueriesTest {
  private static final double LOOP_SECONDS = 0.02;

  private double now;
  private FakeArmIO io;
  private Arm arm;

  @BeforeEach
  void setUp() {
    io = new FakeArmIO();
    arm = new Arm(io, ArmConfig.combatA(), () -> now, () -> true);
    arm.startMotion();
  }

  // 一个控制周期，顺序与机器人周期一致：时间前进 20 ms，先读输入，再写入目标，最后推进计时。
  private void tick(Arm.RollerState roller) {
    now += LOOP_SECONDS;
    io.velocityRadS = 0.0;
    arm.readInputs();
    arm.applyGoal(Arm.PivotState.UP, Math.PI, roller);
    arm.tickMaterial();
    arm.tickMotion(false);
  }

  private void runRoller(Arm.RollerState roller, int cycles) {
    for (int i = 0; i < cycles; i++) {
      tick(roller);
    }
  }

  @Test
  void atTargetNeedsSettleTimeAndMotionTimesOutAfterThreeSeconds() {
    io.positionRad = Math.PI - 0.05;
    for (int i = 0; i < 8; i++) {
      tick(Arm.RollerState.OFF);
      assertFalse(arm.atTarget(Math.PI));
    }
    tick(Arm.RollerState.OFF);
    assertTrue(arm.atTarget(Math.PI));

    io.positionRad = 0.0;
    runRoller(Arm.RollerState.OFF, 140);
    assertFalse(arm.motionTimedOut(Math.PI), "可运动 2.8 秒，还没到 3 秒时限");
    runRoller(Arm.RollerState.OFF, 100);
    assertTrue(arm.motionTimedOut(Math.PI), "可运动 4.8 秒仍未到位");
  }

  @Test
  void hasPieceNeedsObjectCurrentWhileRollerFedLastCycle() {
    io.rollerStatorCurrentAmps = 25.0;
    runRoller(Arm.RollerState.IN, 20);
    assertTrue(arm.hasObject());
    assertTrue(arm.hasPiece());
    // 滚筒停转后观测无效：电流仍然判定有料，但不能确认持有。
    tick(Arm.RollerState.OFF);
    assertTrue(arm.hasObject());
    assertFalse(arm.hasPiece());
  }

  @Test
  void pieceClearedAfterLowCurrentWhileScoringAndJamIsNotCleared() {
    runRoller(Arm.RollerState.SLOW_OUT, 5);
    assertFalse(arm.pieceCleared(), "低电流持续不足 0.15 秒");
    runRoller(Arm.RollerState.SLOW_OUT, 5);
    assertTrue(arm.pieceCleared());

    // 卡料电流：不算离开。
    io.rollerStatorCurrentAmps = 26.0;
    tick(Arm.RollerState.SLOW_OUT);
    assertFalse(arm.pieceCleared());
  }

  @Test
  void feedingForTwoSecondsTimesOutAndClearingEndsTheTimer() {
    runRoller(Arm.RollerState.IN, 50);
    assertFalse(arm.feedTimedOut(), "送料 1 秒");
    runRoller(Arm.RollerState.IN, 60);
    assertTrue(arm.feedTimedOut(), "送料 2.2 秒，物料状态没有变化");
    arm.resetFeedTimer();
    assertFalse(arm.feedTimedOut());
  }

  @Test
  void descoreIsNotFeeding() {
    runRoller(Arm.RollerState.DESCORE, 150);
    assertFalse(arm.feedTimedOut(), "清障不计送料超时");
  }
}
