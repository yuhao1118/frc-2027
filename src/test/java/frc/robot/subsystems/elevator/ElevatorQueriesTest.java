// 电梯对上层流程的查询：停在目标上并稳定 settleSeconds 才算到位；运动超时按可运动时间判定，被限制住时不累计。
// 用假时钟推进时间，IO 用测试替身直接设置位置和速度。
package frc.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.support.FakeElevatorIO;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class ElevatorQueriesTest {
  private static final double LOOP_SECONDS = 0.02;

  private double now;
  private FakeElevatorIO io;
  private ElevatorConfig config;
  private Elevator elevator;

  @BeforeEach
  void setUp() {
    io = new FakeElevatorIO();
    config = ElevatorConfig.combatA();
    elevator = new Elevator(io, config, () -> now, () -> true);
    elevator.startMotion();
  }

  // 一个控制周期：时间前进 20 ms，速度为零，读输入并计时。
  private void tick(boolean held) {
    now += LOOP_SECONDS;
    io.velocityMps = 0.0;
    elevator.readInputs();
    elevator.tickMotion(held);
  }

  @Test
  void atTargetNeedsSettleTimeInsideTolerance() {
    // 距目标 0.01 m，在 0.02 m 容差内；稳定满 0.2 秒之前不算到位。
    io.positionMeters = 1.01;
    int beforeSettle = (int) Math.floor(config.settleSeconds() / LOOP_SECONDS);
    for (int i = 0; i < beforeSettle; i++) {
      tick(false);
      assertFalse(elevator.atTarget(1.0));
    }
    tick(false);
    tick(false);
    assertTrue(elevator.atTarget(1.0), "稳定超过 0.2 秒后算到位");

    // 离开容差后，稳定时间重新计算。
    io.positionMeters = 1.1;
    tick(false);
    assertFalse(elevator.atTarget(1.0));
    io.positionMeters = 1.0;
    tick(false);
    assertFalse(elevator.atTarget(1.0));
  }

  @Test
  void motionTimesOutAfterFourSecondsOfMovableTime() {
    io.positionMeters = 0.0;
    for (int i = 0; i < 150; i++) {
      tick(false);
    }
    assertFalse(elevator.motionTimedOut(1.0), "可运动 3 秒，还没到 4 秒时限");
    for (int i = 0; i < 100; i++) {
      tick(false);
    }
    assertTrue(elevator.motionTimedOut(1.0), "可运动 5 秒仍未到位");
  }

  @Test
  void heldMechanismDoesNotAccumulateMovableTime() {
    io.positionMeters = 0.0;
    for (int i = 0; i < 300; i++) {
      tick(true);
    }
    assertFalse(elevator.motionTimedOut(1.0), "被限制住的 6 秒不累计可运动时间");
  }
}
