// 电梯对上层流程的查询：停在目标上并稳定 settleSeconds 才算到位；运动超时按可运动时间判定，被限制住时不累计。
// 时间用 SimHooks 推进，IO 用测试替身直接设置位置和速度。
package frc.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.support.FakeElevatorIO;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.SimHooks;

class ElevatorQueriesTest {
  private static final double LOOP_SECONDS = 0.02;

  private FakeElevatorIO io;
  private ElevatorConfig config;
  private Elevator elevator;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void setUp() {
    SimHooks.pauseTiming();
    io = new FakeElevatorIO();
    config = ElevatorConfig.combatA();
    elevator = new Elevator(io, config, () -> true);
    elevator.startMotion();
  }

  @AfterEach
  void cleanUp() {
    SimHooks.resumeTiming();
  }

  // 一个控制周期：时间前进 20 ms，速度为零，读输入并计时。
  private void tick(boolean held) {
    SimHooks.stepTiming(LOOP_SECONDS);
    io.velocityMps = 0.0;
    elevator.readInputs();
    elevator.tickMotion(held);
  }

  private void runTicks(int count, boolean held) {
    for (int i = 0; i < count; i++) {
      tick(held);
    }
  }

  @Test
  void atTargetNeedsSettleTimeInsideTolerance() {
    // 距目标 0.01 m，在 0.02 m 容差内。
    io.positionMeters = 1.01;
    runTicks(8, false);
    assertFalse(elevator.atTarget(1.0), "稳定 0.16 秒，不足 0.2 秒");
    runTicks(4, false);
    assertTrue(elevator.atTarget(1.0), "稳定 0.24 秒后算到位");

    // 离开容差后，稳定时间重新计算。
    io.positionMeters = 1.1;
    tick(false);
    assertFalse(elevator.atTarget(1.0));
    io.positionMeters = 1.0;
    runTicks(8, false);
    assertFalse(elevator.atTarget(1.0), "回到容差内，稳定时间从离开容差时重新计算");
    runTicks(4, false);
    assertTrue(elevator.atTarget(1.0));
  }

  @Test
  void startMotionRestartsSettleTime() {
    // 已经停在目标上并稳定：进入新的一步后，要重新稳定一段时间才算到位。
    io.positionMeters = 1.0;
    runTicks(12, false);
    assertTrue(elevator.atTarget(1.0));
    elevator.startMotion();
    tick(false);
    assertFalse(elevator.atTarget(1.0), "进入新的一步，稳定时间重新计算");
  }

  @Test
  void motionTimesOutAfterFourSecondsOfMovableTime() {
    io.positionMeters = 0.0;
    runTicks(150, false);
    assertFalse(elevator.motionTimedOut(1.0), "可运动 3 秒，还没到 4 秒时限");
    runTicks(100, false);
    assertTrue(elevator.motionTimedOut(1.0), "可运动 5 秒仍未到位");
  }

  @Test
  void heldMechanismDoesNotAccumulateMovableTime() {
    io.positionMeters = 0.0;
    runTicks(300, true);
    assertFalse(elevator.motionTimedOut(1.0), "被限制住的 6 秒不累计可运动时间");
  }
}
