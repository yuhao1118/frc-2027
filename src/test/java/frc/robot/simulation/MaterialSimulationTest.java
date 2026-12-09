// 验证 MaterialSimulation：连续送料延迟触发物料事件、未送料不触发、停止/手动取消计时、事件保持。
// 用自定义时钟控制延迟，通过 SimDevice 创建既有 IO 的 SimDevice 并用 SimDeviceSim 验证写入值。
package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.superstructure.SuperstructureState.SystemState;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.SimBoolean;
import org.wpilib.hardware.hal.SimDevice;
import org.wpilib.hardware.hal.SimDevice.Direction;
import org.wpilib.simulation.SimDeviceSim;
import org.wpilib.simulation.SimHooks;

/** MaterialSimulation 模型测试：延迟触发、未送料不触发、取消计时、手动模式、事件保持。 */
class MaterialSimulationTest {
  static {
    assertTrue(HAL.initialize());
  }

  private static final double PERIOD = 0.01;

  private SimDevice armBlockedDevice;
  private SimDevice intakeClearDevice;
  private MaterialSimulation material;
  private double simulatedTime;
  private SimBoolean armBlockedHandle;
  private SimBoolean intakeClearHandle;

  @BeforeEach
  void setUp() {
    SimHooks.resumeTiming();
    // 创建既有 IOSim 的 SimDevice（模拟 ArmIOSim/IntakeIOSim 的创建，含默认值）。
    armBlockedDevice = SimDevice.create("sim:arm:rollerBlocked");
    armBlockedDevice.createBoolean("blocked", Direction.INPUT, false);
    intakeClearDevice = SimDevice.create("sim:intake:linebreak");
    intakeClearDevice.createBoolean("clear", Direction.INPUT, true);
    simulatedTime = 0.0;
    material = new MaterialSimulation(() -> simulatedTime);
    armBlockedHandle = new SimDeviceSim("sim:arm:rollerBlocked").getBoolean("blocked");
    intakeClearHandle = new SimDeviceSim("sim:intake:linebreak").getBoolean("clear");
  }

  @AfterEach
  void tearDown() {
    material.close();
    if (intakeClearDevice != null) {
      intakeClearDevice.close();
    }
    if (armBlockedDevice != null) {
      armBlockedDevice.close();
    }
    SimHooks.pauseTiming();
  }

  @Test
  void groundIntakeDelaysClearFalse() {
    // 0.4s 不足 0.5s，无事件。
    feed(SystemState.CORAL_GROUND_INTAKE, Arm.RollerState.OFF, Intake.RollerState.IN, 40);
    assertTrue(intakeClearHandle.get(), "clear should remain true before 0.5s");
    // 续到 0.6s 超过 0.5s，事件触发：clear=false（有料挡光）。
    feed(SystemState.CORAL_GROUND_INTAKE, Arm.RollerState.OFF, Intake.RollerState.IN, 20);
    assertFalse(intakeClearHandle.get(), "clear should be false after 0.6s of intake IN");
  }

  @Test
  void noFeedingNoEvent() {
    // CORAL_GROUND_INTAKE + intake OFF：1s 后无事件。
    feed(SystemState.CORAL_GROUND_INTAKE, Arm.RollerState.OFF, Intake.RollerState.OFF, 100);
    assertTrue(intakeClearHandle.get(), "no event without actual feeding");
    // IDLE 状态也无事件。
    feed(SystemState.CORAL_IDLE, Arm.RollerState.IDLE, Intake.RollerState.OFF, 100);
    assertTrue(intakeClearHandle.get(), "no event in IDLE");
  }

  @Test
  void stopFeedingResetsTimer() {
    // 送料 0.3s 后停止，再送料 0.3s：计时重置，0.6s 不足连续 0.5s。
    feed(SystemState.CORAL_GROUND_INTAKE, Arm.RollerState.OFF, Intake.RollerState.IN, 30);
    // 停止送料一周期。
    simulatedTime += PERIOD;
    material.update(SystemState.CORAL_GROUND_INTAKE, Arm.RollerState.OFF, Intake.RollerState.OFF);
    // 再送料 0.3s。
    feed(SystemState.CORAL_GROUND_INTAKE, Arm.RollerState.OFF, Intake.RollerState.IN, 30);
    assertTrue(intakeClearHandle.get(), "timer should reset after stop, no event after 0.3s");
  }

  @Test
  void manualModeCancelsTimerKeepsState() {
    // 送料 0.3s 后切手动。
    feed(SystemState.CORAL_GROUND_INTAKE, Arm.RollerState.OFF, Intake.RollerState.IN, 30);
    SimBoolean automatic = new SimDeviceSim("sim:material").getBoolean("automatic");
    automatic.set(false);
    // 手动模式继续送料 0.5s：无事件，已有状态保持。
    feed(SystemState.CORAL_GROUND_INTAKE, Arm.RollerState.OFF, Intake.RollerState.IN, 50);
    assertTrue(intakeClearHandle.get(), "manual mode should not write events");
    // 切回自动，送料 0.6s：事件触发。
    automatic.set(true);
    feed(SystemState.CORAL_GROUND_INTAKE, Arm.RollerState.OFF, Intake.RollerState.IN, 60);
    assertFalse(intakeClearHandle.get(), "automatic mode should resume and fire after 0.5s");
  }

  @Test
  void handoffEventPersistsInIdle() {
    // CORAL_HANDOFF：arm IN + intake OUT → blocked=true、clear=true。
    feed(SystemState.CORAL_HANDOFF, Arm.RollerState.IN, Intake.RollerState.OUT, 60);
    assertTrue(armBlockedHandle.get(), "blocked should be true after handoff");
    assertTrue(intakeClearHandle.get(), "clear should be true after handoff");
    // 动作完成进 IDLE：物料状态保持，不在 Idle 清空。
    feed(SystemState.CORAL_IDLE, Arm.RollerState.IDLE, Intake.RollerState.OFF, 50);
    assertTrue(armBlockedHandle.get(), "blocked should persist after action completes");
    assertTrue(intakeClearHandle.get(), "clear should persist after action completes");
  }

  @Test
  void afterScoreSkipsOffPeriod() {
    // 先设 blocked=true（模拟转运后 arm 持料）。
    armBlockedHandle.set(true);
    // AFTER_SCORE + arm OFF：1s 后不触发出料（不在 Off 期间计出料）。
    feed(SystemState.CORAL_AFTER_SCORE, Arm.RollerState.OFF, Intake.RollerState.OFF, 100);
    assertTrue(armBlockedHandle.get(), "blocked should persist during arm Off period");
    // AFTER_SCORE + arm SLOW_OUT：0.15s 后触发出料 blocked=false。
    feed(SystemState.CORAL_AFTER_SCORE, Arm.RollerState.SLOW_OUT, Intake.RollerState.OFF, 15);
    assertTrue(armBlockedHandle.get(), "0.14s < 0.15s → still blocked");
    feed(SystemState.CORAL_AFTER_SCORE, Arm.RollerState.SLOW_OUT, Intake.RollerState.OFF, 1);
    assertFalse(armBlockedHandle.get(), "0.15s >= 0.15s → unblocked");
  }

  @Test
  void algaePreGetDoesNotAutoPickup() {
    // ALGAE_PRE_GET + arm IN：1s 后不自动抓料（PRE_GET 不自动抓料）。
    feed(SystemState.ALGAE_PRE_GET, Arm.RollerState.IN, Intake.RollerState.OFF, 100);
    assertFalse(armBlockedHandle.get(), "PRE_GET should not auto-pickup");
    // ALGAE_GET + arm IN：0.6s 后 blocked=true。
    feed(SystemState.ALGAE_GET, Arm.RollerState.IN, Intake.RollerState.OFF, 60);
    assertTrue(armBlockedHandle.get(), "GET should confirm material after 0.5s of arm IN");
  }

  // Coral 得分清料 0.15s：PLACE SLOW_OUT 连续达 0.15s 后 blocked=false。
  @Test
  void coralScoreClearingAt015Seconds() {
    armBlockedHandle.set(true);
    feed(SystemState.CORAL_PLACE_SCORE, Arm.RollerState.SLOW_OUT, Intake.RollerState.OFF, 15);
    assertTrue(armBlockedHandle.get(), "0.14s < 0.15s → still blocked");
    feed(SystemState.CORAL_PLACE_SCORE, Arm.RollerState.SLOW_OUT, Intake.RollerState.OFF, 1);
    assertFalse(armBlockedHandle.get(), "0.15s >= 0.15s → unblocked");
  }

  // Algae 得分清料仍 0.5s：OUT 连续达 0.5s 后 blocked=false。
  @Test
  void algaeScoreClearingAt05Seconds() {
    armBlockedHandle.set(true);
    feed(SystemState.ALGAE_SCORE_BARGE, Arm.RollerState.OUT, Intake.RollerState.OFF, 50);
    assertTrue(armBlockedHandle.get(), "0.49s < 0.5s → still blocked");
    feed(SystemState.ALGAE_SCORE_BARGE, Arm.RollerState.OUT, Intake.RollerState.OFF, 1);
    assertFalse(armBlockedHandle.get(), "0.50s >= 0.5s → unblocked");
  }

  // PLACE→AFTER 同清料事件不重启计时：跨阶段累计达 0.15s 才解除。
  @Test
  void placeToAfterDoesNotRestartClearingTimer() {
    armBlockedHandle.set(true);
    feed(SystemState.CORAL_PLACE_SCORE, Arm.RollerState.SLOW_OUT, Intake.RollerState.OFF, 8);
    assertTrue(armBlockedHandle.get(), "0.07s < 0.15s → still blocked");
    feed(SystemState.CORAL_AFTER_SCORE, Arm.RollerState.SLOW_OUT, Intake.RollerState.OFF, 7);
    assertTrue(armBlockedHandle.get(), "0.14s < 0.15s → still blocked");
    feed(SystemState.CORAL_AFTER_SCORE, Arm.RollerState.SLOW_OUT, Intake.RollerState.OFF, 1);
    assertFalse(armBlockedHandle.get(), "0.15s >= 0.15s → unblocked (timer not restarted)");
  }

  // 手动模式不写事件：Coral 得分清料期间切手动，blocked 保持。
  @Test
  void manualModeDoesNotWrite() {
    armBlockedHandle.set(true);
    new SimDeviceSim("sim:material").getBoolean("automatic").set(false);
    feed(SystemState.CORAL_PLACE_SCORE, Arm.RollerState.SLOW_OUT, Intake.RollerState.OFF, 20);
    assertTrue(armBlockedHandle.get(), "Manual mode should not write events");
  }

  /** 连续送料 N 个周期，每周期推进时钟并调用 update。 */
  private void feed(
      SystemState state, Arm.RollerState armRoller, Intake.RollerState intakeRoller, int cycles) {
    for (int i = 0; i < cycles; i++) {
      simulatedTime += PERIOD;
      material.update(state, armRoller, intakeRoller);
    }
  }
}
