// 电梯基础命令的行为：停在目标上并稳定 settleSeconds 才算到位；运动超时按可运动时间判定，复位没完成时不累计。
// 时间用 SimHooks 推进，IO 用测试替身直接设置位置和速度，命令交给默认调度器运行。
package frc.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.support.FakeElevatorIO;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** 电梯基础命令的行为测试：去某个位置时何时算到位、何时运动超时。 */
class ElevatorQueriesTest {
  private static final double LOOP_SECONDS = 0.02;
  // 稳定时间 0.2 秒对应的周期数，再加两个周期留出余量。
  private static final int SETTLE_TICKS = 12;

  private FakeElevatorIO io;
  private ElevatorConfig config;
  private Elevator elevator;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
    // 未调用 TimedRobot.startCompetition() 时框架不公开机器人模式，这里显式通知初始化结束。
    DriverStationBackend.observeUserProgramStarting();
  }

  @BeforeEach
  void setUp() {
    Scheduler.getDefault().cancelAll();
    SimHooks.pauseTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    io = new FakeElevatorIO();
    config = ElevatorConfig.combatA();
    elevator = new Elevator(io, config, () -> true);
  }

  @AfterEach
  void cleanUp() {
    Scheduler.getDefault().cancelAll();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    SimHooks.resumeTiming();
  }

  /** 开始去 target：把命令交给默认调度器。 */
  private Command startMoveTo(double target) {
    Command command = elevator.moveTo(target);
    Scheduler.getDefault().schedule(command);
    return command;
  }

  private boolean isRunning(Command command) {
    return Scheduler.getDefault().isRunning(command);
  }

  // 一个控制周期：时间前进 20 ms，速度为零，读输入，再运行调度器。
  private void tick() {
    SimHooks.stepTiming(LOOP_SECONDS);
    io.velocityMps = 0.0;
    elevator.readInputs();
    Scheduler.getDefault().run();
  }

  private void runTicks(int count) {
    for (int i = 0; i < count; i++) {
      tick();
    }
  }

  private int ticksFor(double seconds) {
    return (int) Math.round(seconds / LOOP_SECONDS);
  }

  @Test
  void moveToCompletesOnlyAfterSettlingInsideTolerance() {
    // 距目标 0.01 m，在 0.02 m 容差内。
    io.positionMeters = 1.01;
    Command command = startMoveTo(1.0);
    runTicks(8);
    assertTrue(isRunning(command), "稳定 0.16 秒，不足 0.2 秒");

    runTicks(4);
    assertFalse(isRunning(command), "稳定 0.24 秒后算到位，命令结束");
  }

  @Test
  void leavingToleranceRestartsSettleTime() {
    // 先离开容差，再回到容差内：稳定时间从回到容差内时重新计算。
    io.positionMeters = 1.1;
    Command command = startMoveTo(1.0);
    tick();
    io.positionMeters = 1.0;
    runTicks(8);
    assertTrue(isRunning(command), "回到容差内，稳定时间从离开容差时重新计算");

    runTicks(4);
    assertFalse(isRunning(command), "稳定 0.24 秒后算到位");
  }

  @Test
  void newMoveRestartsSettleTime() {
    // 已经停在目标上并稳定：发起一次新的运动后，要重新稳定一段时间才算到位。
    io.positionMeters = 1.0;
    Command first = startMoveTo(1.0);
    runTicks(SETTLE_TICKS);
    assertFalse(isRunning(first), "第一次运动稳定后到位");

    Command second = startMoveTo(1.0);
    tick();
    assertTrue(isRunning(second), "进入新的一次运动，稳定时间重新计算");
    runTicks(SETTLE_TICKS - 1);
    assertFalse(isRunning(second), "重新稳定 0.2 秒后到位");
  }

  @Test
  void moveTimesOutAfterFourSecondsOfMovableTime() {
    io.positionMeters = 0.0;
    Command command = startMoveTo(1.0);
    runTicks(ticksFor(3.0));
    assertFalse(elevator.inFault(), "可运动 3 秒，还没到 4 秒时限");
    assertTrue(isRunning(command));

    runTicks(ticksFor(2.0));
    assertTrue(elevator.inFault(), "可运动 5 秒仍未到位");
    assertTrue(io.stopped, "运动超时后零输出");
  }

  @Test
  void waitingForResetDoesNotAccumulateMovableTime() {
    io.initialized = false;
    io.positionMeters = 0.0;
    Command command = startMoveTo(1.0);
    runTicks(ticksFor(6.0));
    assertFalse(elevator.inFault(), "等待复位的 6 秒不累计可运动时间");
    assertTrue(isRunning(command));

    // 复位完成后开始累计可运动时间：可运动满 4 秒仍未到位才超时。
    io.initialized = true;
    runTicks(ticksFor(3.0));
    assertFalse(elevator.inFault(), "复位后可运动 3 秒，还没到 4 秒时限");
    runTicks(ticksFor(2.0));
    assertTrue(elevator.inFault(), "复位后可运动 5 秒仍未到位");
  }
}
