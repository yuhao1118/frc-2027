// 通过真实调度器验证上层根图：请求、到位、移动中改目标、超时停止和取消。
// 电梯用 FakeElevatorIO，位置由测试显式设置，不经过 CTRE 仿真链。
package frc.robot.superstructure;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.support.FakeElevatorIO;
import java.util.List;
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
import org.wpilib.system.Timer;

/** 根图行为测试：每个周期推进仿真时间、读输入，再让默认调度器执行根图。 */
class SuperstructureTest {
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
    io.positionMeters = config.lowerSetpointMeters();
    elevator = new Elevator(io, config, Timer::getTimestamp, RobotState::isEnabled);
    superstructure = new Superstructure(elevator, config);
    // 与 OpMode.start 相同：构图后交给默认调度器。
    rootGraph = superstructure.buildRootGraph();
    Scheduler.getDefault().schedule(rootGraph);
    tick();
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

  // 当前占用电梯的命令名；空列表表示电梯空闲，由控制器保持目标。
  private List<String> elevatorCommands() {
    return Scheduler.getDefault().getRunningCommandsFor(elevator).stream()
        .map(Command::name)
        .toList();
  }

  @Test
  void requestReachesSetpointThenLeavesElevatorHolding() {
    superstructure.requestUpper();
    tick();
    assertEquals(List.of("Superstructure/MoveToUpper"), elevatorCommands());
    assertEquals(config.upperSetpointMeters(), io.targetMeters, 1e-9);

    // 到位并稳定 settleSeconds 后动作结束；电梯没有命令占用，目标保持在设定点。
    arriveAt(config.upperSetpointMeters());
    tick((int) Math.ceil(config.settleSeconds() / 0.01) + 3);
    assertTrue(elevatorCommands().isEmpty());
    assertEquals(config.upperSetpointMeters(), io.targetMeters, 1e-9);
    assertTrue(elevator.atTarget(config.upperSetpointMeters()));
  }

  @Test
  void requestDuringMoveChangesTargetImmediately() {
    superstructure.requestUpper();
    tick();
    assertEquals(config.upperSetpointMeters(), io.targetMeters, 1e-9);

    // 移动中再按键：当前动作被取消，新目标立即下发。
    superstructure.requestLower();
    tick();
    tick();
    assertEquals(config.lowerSetpointMeters(), io.targetMeters, 1e-9);
  }

  @Test
  void timeoutStopsOutputUntilNewRequest() {
    superstructure.requestUpper();
    // 位置始终不动，推进到超时之后。
    tick((int) Math.ceil(config.timeoutSeconds() / 0.01) + 3);
    assertTrue(io.stopped);
    assertEquals(List.of("Superstructure/Stopped"), elevatorCommands());

    // 新请求把电梯带回动作状态，输出恢复。
    superstructure.requestLower();
    tick();
    tick();
    assertFalse(io.stopped);
    assertEquals(config.lowerSetpointMeters(), io.targetMeters, 1e-9);
  }

  @Test
  void cancellingRootGraphStopsElevator() {
    superstructure.requestUpper();
    tick();
    Scheduler.getDefault().cancel(rootGraph);
    assertTrue(io.stopped);
    assertTrue(elevatorCommands().isEmpty());
  }

  @Test
  void disablingCancelsMoveAndStopsOutput() {
    superstructure.requestUpper();
    tick();
    setEnabled(false);
    tick();
    assertTrue(io.stopped);
    assertTrue(elevatorCommands().isEmpty());
  }
}
