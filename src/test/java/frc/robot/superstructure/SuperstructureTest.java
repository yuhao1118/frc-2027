// 通过真实调度器验证上层根图：请求、到位、移动中改目标、超时停止、取消和禁用。
// 电梯用 FakeElevatorIO，位置由测试显式设置，不经过 CTRE 仿真链。
package frc.robot.superstructure;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.power.PowerProfile;
import frc.robot.superstructure.Superstructure.Goal;
import frc.robot.superstructure.Superstructure.Status;
import frc.robot.support.FakeElevatorIO;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** 根图行为测试：每个周期推进仿真时间、读输入，再让默认调度器执行根图。 */
class SuperstructureTest {
  private static final double UPPER = SuperstructureConstants.UPPER_METERS;
  private static final double LOWER = SuperstructureConstants.LOWER_METERS;

  private FakeElevatorIO io;
  private ElevatorConfig config;
  private Elevator elevator;
  private Superstructure superstructure;
  private Command rootGraph;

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
    setEnabled(true);
    io = new FakeElevatorIO();
    config = ElevatorConfig.combatA();
    io.positionMeters = LOWER;
    elevator = new Elevator(io, config, RobotState::isEnabled);
    // 与实车一致：按键被处理之前，电梯的输入已经读过一次。
    elevator.readInputs();
    superstructure = new Superstructure(elevator);
    // 与 OpMode.start 相同：构图后交给默认调度器。第一个周期由各测试自己推进，
    // 这样验证复位流程的测试可以先设置复位状态。
    rootGraph = superstructure.buildRootGraph();
    Scheduler.getDefault().schedule(rootGraph);
  }

  @AfterEach
  void cleanUp() {
    Scheduler.getDefault().cancelAll();
    setEnabled(false);
    SimHooks.resumeTiming();
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  private void tick() {
    SimHooks.stepTiming(0.01);
    elevator.readInputs();
    Scheduler.getDefault().run();
  }

  /** 推进到条件成立，最多 maxCycles 个周期。 */
  private void runUntil(BooleanSupplier condition, int maxCycles) {
    for (int i = 0; i < maxCycles && !condition.getAsBoolean(); i++) {
      tick();
    }
  }

  private void tick(int cycles) {
    for (int i = 0; i < cycles; i++) {
      tick();
    }
  }

  /** 模拟电梯已经停在 target：位置等于目标且速度为零。 */
  private void arriveAt(double target) {
    io.positionMeters = target;
    io.velocityMps = 0;
  }

  /** 当前占用电梯的命令名。 */
  private List<String> elevatorCommands() {
    return Scheduler.getDefault().getRunningCommandsFor(elevator).stream()
        .map(Command::name)
        .toList();
  }

  @Test
  void requestReachesUpperThenHoldsThere() {
    superstructure.requestUpper();
    // 请求立即提交给动作状态，动作状态写入上位目标。
    runUntil(() -> io.targetMeters == UPPER, 5);
    assertEquals(PowerProfile.ELEVATOR_UP, superstructure.powerIntent());
    assertEquals("MOVE_UPPER", superstructure.stateName());
    assertEquals(List.of("Elevator/MoveTo"), elevatorCommands());

    // 到位并稳定后动作完成，回到等待状态；等待状态保持到达的位置。
    arriveAt(UPPER);
    runUntil(
        () -> "IDLE".equals(superstructure.stateName()),
        (int) Math.ceil(config.settleSeconds() / 0.01) + 5);
    assertEquals(PowerProfile.NORMAL, superstructure.powerIntent());
    assertEquals(List.of("Superstructure/IDLE", "Elevator/Hold"), elevatorCommands());
    assertEquals(UPPER, io.targetMeters, 1e-9);
  }

  @Test
  void requestDuringMoveChangesTargetImmediately() {
    superstructure.requestUpper();
    runUntil(() -> io.targetMeters == UPPER, 5);

    // 待处理请求尚未替换正在执行的请求。
    superstructure.requestLower();
    assertEquals(PowerProfile.ELEVATOR_UP, superstructure.powerIntent());
    runUntil(() -> io.targetMeters == LOWER, 5);
    assertEquals(PowerProfile.NORMAL, superstructure.powerIntent());
    assertEquals("MOVE_LOWER", superstructure.stateName());
    assertEquals(List.of("Elevator/MoveTo"), elevatorCommands());
  }

  // 在基础命令完成和图处理完成之间提交新目标，覆盖两者同一调度周期的情况。
  @Test
  void completingMoveDoesNotLoseNextRequest() {
    superstructure.requestUpper();
    runUntil(() -> io.targetMeters == UPPER, 5);
    arriveAt(UPPER);
    runUntil(() -> !elevatorCommands().contains("Elevator/MoveTo"), 30);
    superstructure.requestLower();
    runUntil(() -> io.targetMeters == LOWER, 5);
    assertEquals(LOWER, io.targetMeters);
  }

  @Test
  void timeoutStopsOutputUntilNewRequest() {
    superstructure.requestUpper();
    runUntil(() -> io.targetMeters == UPPER, 5);

    // 位置始终不动，推进到超时之后：输出为零，进入停止状态。
    tick((int) Math.ceil(config.timeoutSeconds() / 0.01) + 3);
    assertTrue(io.stopped);
    assertEquals("FAULT_LATCHED", superstructure.stateName());
    assertEquals(List.of("Superstructure/FAULT_LATCHED", "Elevator/Stop"), elevatorCommands());

    // 新请求把电梯带回动作状态，输出恢复。
    superstructure.requestLower();
    runUntil(() -> io.targetMeters == LOWER, 10);
    assertFalse(io.stopped);
  }

  @Test
  void requestDuringResetIsDiscarded() {
    io.initialized = false;
    elevator.readInputs();
    superstructure.requestUpper();
    tick(5);

    // 复位期间按键被丢弃：一直停在等待状态，不下发位置目标，复位照常推进。
    assertEquals("IDLE", superstructure.stateName());
    assertTrue(Double.isNaN(io.targetMeters));
    int resetCallsSoFar = io.resetCalls;
    tick(3);
    assertEquals(resetCallsSoFar + 3, io.resetCalls, "复位期间每个周期都推进复位");

    // 复位完成后不会补执行复位期间按的键：等待状态保持当前位置。
    io.initialized = true;
    runUntil(() -> io.targetMeters == LOWER, 5);
    assertEquals("IDLE", superstructure.stateName());
    assertEquals(LOWER, io.targetMeters, 1e-9);

    // 复位完成后重新按键才执行。
    superstructure.requestUpper();
    runUntil(() -> io.targetMeters == UPPER, 5);
    assertEquals(PowerProfile.ELEVATOR_UP, superstructure.powerIntent());
    assertEquals("MOVE_UPPER", superstructure.stateName());
    assertEquals(List.of("Elevator/MoveTo"), elevatorCommands());
  }

  @Test
  void resetTimeoutStopsUntilNewRequest() {
    io.initialized = false;
    io.resetTimedOut = true;
    superstructure.requestUpper();
    tick(3);

    // 复位超时按故障处理：输出为零，进入停止状态，等待着的请求被清掉。
    assertTrue(io.stopped);
    assertEquals("FAULT_LATCHED", superstructure.stateName());

    // 再请求一次后离开停止状态：新请求被执行，复位重新推进。
    io.resetTimedOut = false;
    superstructure.requestLower();
    runUntil(() -> "MOVE_LOWER".equals(superstructure.stateName()), 5);
    assertEquals(PowerProfile.NORMAL, superstructure.powerIntent());
    assertEquals("MOVE_LOWER", superstructure.stateName());
    int resetCallsSoFar = io.resetCalls;
    tick(3);
    assertEquals(resetCallsSoFar + 3, io.resetCalls, "离开停止状态后每个周期都推进复位");
  }

  @Test
  void cancellingRootGraphStopsElevator() {
    superstructure.requestUpper();
    runUntil(() -> io.targetMeters == UPPER, 5);
    Scheduler.getDefault().cancel(rootGraph);
    assertTrue(io.stopped);
    assertEquals(PowerProfile.NORMAL, superstructure.powerIntent());
    assertTrue(elevatorCommands().isEmpty());
  }

  @Test
  void disablingCancelsMoveAndStopsOutput() {
    superstructure.requestUpper();
    runUntil(() -> io.targetMeters == UPPER, 5);
    setEnabled(false);
    tick();
    assertTrue(io.stopped);
    assertEquals(PowerProfile.NORMAL, superstructure.powerIntent());
    assertTrue(elevatorCommands().isEmpty());
  }

  @Test
  void eachRequestHasItsOwnStableCompletionAndLiveReadiness() {
    var old = superstructure.request(Goal.UPPER);
    var up = superstructure.request(Goal.UPPER);
    assertEquals(Status.SUPERSEDED, old.status());
    assertEquals("PENDING", up.blockedBy());
    tick(4);
    assertEquals("MOVING", up.blockedBy());
    arriveAt(UPPER);
    tick(2);
    arriveAt(LOWER);
    tick(2);
    assertFalse(up.ready());
    arriveAt(UPPER);
    runUntil(up::ready, 30);
    assertTrue(up.ready());
    arriveAt(LOWER);
    tick();
    assertTrue(up.succeeded());
    assertEquals("LEFT_TARGET", up.blockedBy());
    var next = superstructure.request(Goal.UPPER);
    assertFalse(next.ready());
    assertEquals("REPLACED", up.blockedBy());
    tick(3);
    Scheduler.getDefault().cancel(rootGraph);
    assertEquals(Status.CANCELLED, next.status());
    assertEquals("NO_ROOT", superstructure.request(Goal.UPPER).reason());
  }

  @Test
  void withdrawnMoveDoesNotConsumeNewRequest() {
    var first = superstructure.request(Goal.UPPER);
    tick(4);
    var next = superstructure.request(Goal.LOWER);
    first.withdraw();
    tick(4);
    assertEquals(Status.CANCELLED, first.status());
    assertEquals(Status.RUNNING, next.status());
    assertEquals(LOWER, io.targetMeters);
    first.withdraw();
    tick(20);
    assertTrue(next.ready());
  }

  @Test
  void autoCannotRearmAfterFaultOrQueueDuringReset() {
    io.initialized = false;
    tick();
    var rejected = superstructure.request(Goal.UPPER);
    assertEquals(Status.REJECTED, rejected.status());
    assertEquals("RESETTING", rejected.reason());
    io.initialized = true;
    tick(4);
    assertEquals(LOWER, io.targetMeters);
    var up = superstructure.request(Goal.UPPER);
    tick(5);
    io.connected = false;
    tick(3);
    assertEquals(Status.FAULT, up.status());
    io.connected = true;
    tick();
    assertEquals(Status.REJECTED, superstructure.request(Goal.LOWER).status());
    assertTrue(io.stopped);
    superstructure.requestLower();
    tick(5);
    assertFalse(io.stopped);
  }

  @Test
  void requestsAroundSettleAreNeverLost() {
    // 在稳定边界前后各探一拍，不假设框架如何安排父、子协程的唤醒顺序。
    int stableCycles = (int) Math.round(config.settleSeconds() / .01);
    for (int offset = -1; offset <= 2; offset++) {
      var up = superstructure.request(Goal.UPPER);
      runUntil(() -> io.targetMeters == UPPER, 6);
      arriveAt(UPPER);
      tick(stableCycles + offset);
      var next = superstructure.request(Goal.LOWER);
      runUntil(() -> io.targetMeters == LOWER, 6);
      assertEquals(LOWER, io.targetMeters);
      assertTrue(up.succeeded() || up.status() == Status.SUPERSEDED);
      arriveAt(LOWER);
      runUntil(next::ready, stableCycles + 6);
      assertTrue(next.ready());
    }
  }

  @Test
  void faultDuringRetargetCannotCompleteEitherRequest() {
    var moving = superstructure.request(Goal.UPPER);
    tick(4);
    var pending = superstructure.request(Goal.LOWER);
    io.connected = false;
    tick(4);
    assertFalse(moving.succeeded());
    assertEquals(Status.FAULT, pending.status());
    assertEquals("DISCONNECTED", pending.reason());
    assertTrue(io.stopped);
  }
}
