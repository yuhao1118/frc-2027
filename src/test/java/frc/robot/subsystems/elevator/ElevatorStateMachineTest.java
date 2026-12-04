// 用 fake clock 与 fake IO 验证电梯状态机：goal 钳制、超时锁定、稳定转移、请求序号单次。
// 不依赖完整 Robot 循环，只测纯算法边界。
package frc.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.support.FakeElevatorIO;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

/** 电梯状态机与边界的小检查（fake clock，不跑整机 sim）。 */
class ElevatorStateMachineTest {
  static {
    assertTrue(HAL.initialize());
  }

  private static final class FakeClock {
    double now;

    double get() {
      return now;
    }
  }

  private FakeElevatorIO io;
  private ElevatorConfig config;
  private FakeClock clock;
  private BooleanSupplier enabled;
  private Elevator elevator;

  @BeforeEach
  void setUp() {
    io = new FakeElevatorIO();
    config = ElevatorConfig.combatA();
    clock = new FakeClock();
    enabled = () -> true;
    elevator = new Elevator(io, config, clock::get, enabled);
  }

  @Test
  void goalClampsToTravelRange() {
    assertEquals(config.maxMeters(), config.clampGoal(100.0));
    assertEquals(config.minMeters(), config.clampGoal(-5.0));
    assertEquals(0.5, config.clampGoal(0.5));
  }

  @Test
  void requestSequenceIncrementsOncePerRequest() {
    long before = elevator.requestSequence();
    elevator.requestGoal(config.upperSetpointMeters());
    assertEquals(before + 1, elevator.requestSequence());
    // 重复同 goal 仍 +1。
    elevator.requestGoal(config.upperSetpointMeters());
    assertEquals(before + 2, elevator.requestSequence());
  }

  @Test
  void movingTimesOutToTimeoutThenRequestUnlocks() {
    // 首周期 enabled 消费 resetPending，goal=当前位置。
    io.positionMeters = config.minMeters();
    elevator.readInputs();
    elevator.updateControl();
    assertEquals(Elevator.State.IDLE, elevator.state());

    // 请求一个达不到的目标（卡住位置不变），推进超过超时时间。
    elevator.requestGoal(config.upperSetpointMeters());
    clock.now += 0.01;
    elevator.readInputs();
    elevator.updateControl();
    assertEquals(Elevator.State.MOVING, elevator.state());

    // 推进到超时之后，位置始终未变，应转 TIMEOUT 且零电压。
    clock.now += config.timeoutSeconds() + 0.1;
    elevator.readInputs();
    elevator.updateControl();
    assertEquals(Elevator.State.TIMEOUT, elevator.state());
    assertEquals(0.0, io.appliedVolts, 1e-9);

    // 新请求解锁回 MOVING。
    elevator.requestGoal(config.lowerSetpointMeters());
    clock.now += 0.01;
    elevator.readInputs();
    elevator.updateControl();
    assertEquals(Elevator.State.MOVING, elevator.state());
  }

  @Test
  void movingSettlesToHolding() {
    io.positionMeters = config.minMeters();
    elevator.readInputs();
    elevator.updateControl();
    elevator.requestGoal(config.upperSetpointMeters());
    clock.now += 0.01;
    elevator.readInputs();
    elevator.updateControl();
    assertEquals(Elevator.State.MOVING, elevator.state());

    // 模拟到达目标且速度稳定：位置=goal，速度=0。
    io.positionMeters = config.upperSetpointMeters();
    io.velocityMps = 0.0;
    clock.now += 0.01;
    elevator.readInputs();
    elevator.updateControl();
    // 稳定计时开始。
    assertEquals(Elevator.State.MOVING, elevator.state());

    // 持续稳定超过 settleSeconds 后转 HOLDING。
    clock.now += config.settleSeconds() + 0.01;
    elevator.readInputs();
    elevator.updateControl();
    assertEquals(Elevator.State.HOLDING, elevator.state());
  }

  @Test
  void disabledForcesZeroVoltage() {
    io.positionMeters = config.upperSetpointMeters();
    elevator.readInputs();
    elevator.updateControl();
    elevator.requestGoal(config.upperSetpointMeters());
    clock.now += 0.01;
    elevator.readInputs();
    elevator.updateControl();

    // 切到 disabled：电压出口门控强制零电压。
    enabled = () -> false;
    Elevator disabledElevator = new Elevator(io, config, clock::get, enabled);
    disabledElevator.readInputs();
    disabledElevator.updateControl();
    assertEquals(0.0, io.appliedVolts, 1e-9);
  }
}
