// 通过生产请求链验证 Superstructure 状态机：取转放完整路径、L1/Algae 分支、松键续转运、
// 改选 pending、故障重新武装、Off0→After25A、运动与物料超时、自动隔离。
// FakeIO 设置原始传感器并注入 clock；至少一条路径用实际 SimIO 确认机构能稳定到位。
package frc.robot.subsystems.superstructure;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Constants;
import frc.robot.field.FieldConstants;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmConfig;
import frc.robot.subsystems.arm.ArmIO;
import frc.robot.subsystems.arm.ArmIOSim;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeConfig;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.superstructure.SuperstructureState.AlgaeScoreTarget;
import frc.robot.subsystems.superstructure.SuperstructureState.ArmSide;
import frc.robot.subsystems.superstructure.SuperstructureState.Mode;
import frc.robot.subsystems.superstructure.SuperstructureState.SystemState;
import frc.robot.support.FakeArmIO;
import frc.robot.support.FakeElevatorIO;
import frc.robot.support.FakeIntakeIO;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/** Superstructure 生产请求链测试。 */
class SuperstructureTest {
  static {
    assertTrue(HAL.initialize());
  }

  private static final class FakeClock {
    double now;

    double get() {
      return now;
    }
  }

  private FakeClock clock;
  private boolean enabled;
  // reef 感知测试供应商：默认蓝方、precise、远离 reef 的安全位姿。
  private Pose2d testPose = new Pose2d(0.5, 0.5, Rotation2d.ZERO);
  private boolean testAllianceKnown = true;
  private boolean testRedAlliance = false;
  private boolean testPrecise = true;
  private static final double TEST_FIELD_LENGTH = 17.548249;
  private FakeElevatorIO elevatorIO;
  private FakeArmIO armIO;
  private FakeIntakeIO intakeIO;
  private Elevator elevator;
  private Arm arm;
  private Intake intake;
  private Superstructure superstructure;
  private SuperstructureInputs currentInputs;

  private Translation2d testReefCenter() {
    if (testRedAlliance) {
      return new Translation2d(
          TEST_FIELD_LENGTH - FieldConstants.BLUE_REEF_CENTER.getX(),
          FieldConstants.BLUE_REEF_CENTER.getY());
    }
    return FieldConstants.BLUE_REEF_CENTER;
  }

  @BeforeEach
  void setUp() {
    clock = new FakeClock();
    enabled = true;
    elevatorIO = new FakeElevatorIO();
    armIO = new FakeArmIO();
    intakeIO = new FakeIntakeIO();
    BooleanSupplier enabledSup = () -> enabled;
    DoubleSupplier clockSup = clock::get;
    elevator = new Elevator(elevatorIO, ElevatorConfig.combatA(), clockSup, enabledSup);
    arm = new Arm(armIO, ArmConfig.combatA(), clockSup, enabledSup);
    intake = new Intake(intakeIO, IntakeConfig.combatA(), clockSup, enabledSup);
    superstructure =
        new Superstructure(
            elevator,
            arm,
            intake,
            clockSup,
            () -> testPose,
            () -> testAllianceKnown,
            () -> testPrecise,
            this::testReefCenter);
    currentInputs = idleInputs();
  }

  @AfterEach
  void cleanUp() {
    // 关闭机构避免资源泄漏。
    if (elevator != null) {
      elevator.close();
    }
    if (arm != null) {
      arm.close();
    }
    if (intake != null) {
      intake.close();
    }
  }

  // 全 false 输入（connected+enabled）。
  private static SuperstructureInputs idleInputs() {
    return new SuperstructureInputs(
        true, true, false, false, false, false, false, false, false, false, false, false, false,
        false, false, false, false);
  }

  private SuperstructureInputs inputs(
      boolean lt,
      boolean rb,
      boolean rt,
      boolean a,
      boolean b,
      boolean x,
      boolean y,
      boolean back,
      boolean dpadUp,
      boolean dpadDown,
      boolean dpadLeft,
      boolean dpadRight,
      boolean xRising,
      boolean backRising,
      boolean bRising) {
    return new SuperstructureInputs(
        true,
        true,
        lt,
        rb,
        rt,
        a,
        b,
        x,
        y,
        back,
        dpadUp,
        dpadDown,
        dpadLeft,
        dpadRight,
        xRising,
        backRising,
        bRising);
  }

  private void tick() {
    clock.now += 0.02;
    elevator.readInputs();
    arm.readInputs();
    intake.readInputs();
    superstructure.update(currentInputs);
  }

  // 把所有机构姿态设到当前 state 的 stageTarget（直接用 Superstructure 的锁定 stageTarget）。
  private void snapToStageTarget() {
    var st = superstructure.stageTarget();
    elevatorIO.positionMeters = st.elevatorMeters();
    elevatorIO.velocityMps = 0;
    armIO.positionRad = st.armRad();
    armIO.velocityRadS = 0;
    intakeIO.positionRad = st.intakeRad();
    intakeIO.velocityRadS = 0;
  }

  // 推进直到条件满足或超时，每周期 snap 到 stageTarget 模拟到位。
  private void runUntil(BooleanSupplier done, int maxTicks) {
    for (int i = 0; i < maxTicks; i++) {
      tick();
      if (done.getAsBoolean()) {
        return;
      }
      snapToStageTarget();
    }
  }

  // 推进 debouncer 到稳定（0.15s coral / 0.25s algae），保持当前 inputs。
  private void settleDebouncer(double amps, int ticks) {
    armIO.rollerStatorCurrentAmps = amps;
    for (int i = 0; i < ticks; i++) {
      tick();
    }
  }

  // ===== 完整取转放路径：持续按住 RT，arm 取得 CORAL_ARM 后释放 =====

  @Test
  void coralGroundIntakeToHandoffToIdleCompletePath() {
    // RT held → GROUND_INTAKE。
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    // 设 linebreak=false（有料），intake Down+stable → PRE_HANDOFF。
    intakeIO.linebreak = false;
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.CORAL_PRE_HANDOFF, 10);
    assertEquals(SystemState.CORAL_PRE_HANDOFF, superstructure.state());
    // PRE_HANDOFF 到点 → HANDOFF（RT 仍按住）。
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 20);
    assertEquals(SystemState.CORAL_HANDOFF, superstructure.state());
    // arm 25A → hasObject → HeldPiece=CORAL_ARM → IDLE（RT 仍按住，动作完成标记）。
    intakeIO.linebreak = true; // coral moved to arm
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    // 松 RT → 动作完成，等键松开才接受新动作。
    currentInputs = idleInputs();
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
  }

  // ===== 松 RT 后 LT 续转运：验证真正 CORAL_INTAKE + 新 LT 的续转运 =====

  @Test
  void releaseRTThenLTContinuesTransfer() {
    // RT held → GROUND_INTAKE → hasCoral → CORAL_INTAKE → PRE_HANDOFF。
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    intakeIO.linebreak = false;
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.CORAL_PRE_HANDOFF, 10);
    assertEquals(HeldPiece.CORAL_INTAKE, superstructure.heldPiece());
    // 松 RT → IDLE（保留 CORAL_INTAKE，停止送料）。
    currentInputs = idleInputs();
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertEquals(HeldPiece.CORAL_INTAKE, superstructure.heldPiece());
    // LT + L4 → PRE_TRANSFER（续转运）。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_PRE_TRANSFER, superstructure.state());
    // PRE_TRANSFER 到点 → HANDOFF（LT 按住）。
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 20);
    assertEquals(SystemState.CORAL_HANDOFF, superstructure.state());
    // arm 25A → hasObject → CORAL_ARM → LT 续 → PREPARE_SCORE。
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
  }

  // ===== L1 反转转运：持 CORAL_ARM 选 L1 → REVERSE_HANDOFF =====

  @Test
  void coralL1ReverseHandoffFromCoralArm() {
    // 取得 CORAL_ARM（RT 持续按住完成转运）。
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    intakeIO.linebreak = false;
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 30);
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    // 松 RT，等动作完成标记清除。
    currentInputs = idleInputs();
    tick();
    tick();
    // 选 L1 + LT → REVERSE_HANDOFF。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, true, false,
            false, false);
    tick();
    tick();
    assertEquals(SystemState.CORAL_REVERSE_HANDOFF, superstructure.state());
  }

  // ===== Algae Y reef 取 + POST_GET → REST =====

  @Test
  void algaeYReefGetToRestCompletePath() {
    // X 切 Algae → Y 取高 → POST_GET → REST。
    currentInputs =
        inputs(
            false, false, false, false, false, false, true, false, false, false, false, false, true,
            false, false);
    tick();
    assertEquals(Mode.ALGAE, superstructure.mode());
    // Y held + DpadUp=High → PRE_GET。
    currentInputs =
        new SuperstructureInputs(
            true, true, false, false, false, false, false, false, true, false, true, false, false,
            false, false, false, false);
    tick();
    assertEquals(SystemState.ALGAE_PRE_GET, superstructure.state());
    runUntil(() -> superstructure.state() == SystemState.ALGAE_GET, 20);
    assertEquals(SystemState.ALGAE_GET, superstructure.state());
    // arm hasObject → POST_GET → REST。
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.ALGAE_ARM, superstructure.heldPiece());
    runUntil(() -> superstructure.state() == SystemState.ALGAE_REST, 30);
    assertEquals(SystemState.ALGAE_REST, superstructure.state());
  }

  // ===== X 从 Idle 切 mode 保留 HeldPiece =====

  @Test
  void xToggleModeFromIdlePreservesHeldPiece() {
    // 取得 CORAL_ARM。
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    intakeIO.linebreak = false;
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 30);
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    // 松 RT，等动作完成标记清除。
    currentInputs = idleInputs();
    tick();
    tick();
    // X 切 Algae（从 Idle）。
    currentInputs =
        inputs(
            false, false, false, false, false, false, true, false, false, false, false, false, true,
            false, false);
    tick();
    assertEquals(Mode.ALGAE, superstructure.mode());
    // 持 CORAL_ARM → Idle 按 CoralIdle（归属保持，模式不匹配只保持 Idle）。
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
  }

  // ===== 故障重新武装：键全松+新请求 =====

  @Test
  void faultRearmRequiresAllKeysReleasedThenNewRequest() {
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    // 强制超时进 FAULT（运动超时 4s）。
    clock.now += 5.0;
    tick();
    assertTrue(superstructure.faultLatched());
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    // RT 仍按住 → 不 rearm。
    tick();
    assertTrue(superstructure.faultLatched());
    // 松所有键 → rearm。
    currentInputs = idleInputs();
    tick();
    assertFalse(superstructure.faultLatched());
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    // 新请求 → 恢复 Idle。
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertFalse(superstructure.faultLatched());
  }

  // ===== Off0→After25A：25A 卡料不清空，AFTER 立即出料但持续卡料 → MATERIAL_TIMEOUT =====

  @Test
  void off0ThenAfter25ADoesNotClearEarlyAndTimesOut() {
    // 取得 CORAL_ARM（RT 持续按住完成转运）。
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    intakeIO.linebreak = false;
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 30);
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    // 松 RT，等动作完成标记清除。
    currentInputs = idleInputs();
    tick();
    tick();
    // LT + L4 → PREPARE_SCORE。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    // RB → START_SCORE → PLACE_SCORE → AFTER_SCORE。
    snapToStageTarget();
    currentInputs =
        inputs(
            true, true, false, false, false, false, false, false, false, false, false, false, false,
            false, false);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_AFTER_SCORE, 30);
    assertEquals(SystemState.CORAL_AFTER_SCORE, superstructure.state());
    // AFTER 持料时立即出料（SLOW_OUT，不等 ready），但电流保持 25A（卡料）。
    snapToStageTarget();
    armIO.rollerStatorCurrentAmps = 25.0;
    // 累计送料计时（AFTER 立即启用 SLOW_OUT，物料计时从首 tick 开始）。
    for (int i = 0; i < 10; i++) {
      tick();
    }
    // 物料超时 2s → FAULT_LATCHED（不是运动超时）。
    clock.now += 2.1;
    tick();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(superstructure.faultLatched());
    // 归属保留。
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    // 当周期全部 pivot/roller/centering 电压零。
    assertEquals(0.0, armIO.appliedVolts, 1e-9);
    assertEquals(0.0, armIO.rollerAppliedVolts, 1e-9);
    assertEquals(0.0, intakeIO.appliedVolts, 1e-9);
    assertEquals(0.0, intakeIO.rollerVolts, 1e-9);
    assertEquals(0.0, intakeIO.centeringVolts, 1e-9);
  }

  // ===== After 清空：低电流 + HasObject=false → HeldPiece=NONE → IDLE =====

  @Test
  void afterScoreClearsOnLowCurrentAndHasObjectFalse() {
    // 取得 CORAL_ARM。
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    intakeIO.linebreak = false;
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 30);
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    currentInputs = idleInputs();
    tick();
    tick();
    // LT + L4 → PREPARE → START → PLACE → AFTER。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    snapToStageTarget();
    currentInputs =
        inputs(
            true, true, false, false, false, false, false, false, false, false, false, false, false,
            false, false);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_AFTER_SCORE, 30);
    snapToStageTarget();
    // AFTER 持料时立即出料（SLOW_OUT，不等 ready），电流 0A → HasObject=false → 清空。
    // 清空后等三轴回收到位（ready）才结束，按原 After 目标走完安全回收。
    armIO.rollerStatorCurrentAmps = 0.0;
    for (int i = 0; i < 20; i++) {
      tick();
    }
    assertEquals(HeldPiece.NONE, superstructure.heldPiece());
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
  }

  // ===== 运动超时：未到位 → FAULT =====

  @Test
  void motionTimeoutEntersFault() {
    // 取得 CORAL_ARM。
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    intakeIO.linebreak = false;
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 30);
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    currentInputs = idleInputs();
    tick();
    tick();
    // LT + L4 → PREPARE_SCORE。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    // 不 snap 到点，推进 5s → 运动超时（电梯 4s）。
    clock.now += 5.0;
    tick();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(superstructure.faultLatched());
  }

  // ===== 5..25A 当前样本阻止清空 =====

  @Test
  void midRangeCurrentPreventsClearing() {
    // 取得 CORAL_ARM 并到 AFTER_SCORE。
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    intakeIO.linebreak = false;
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 30);
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    currentInputs = idleInputs();
    tick();
    tick();
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    snapToStageTarget();
    currentInputs =
        inputs(
            true, true, false, false, false, false, false, false, false, false, false, false, false,
            false, false);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_AFTER_SCORE, 30);
    snapToStageTarget();
    // 5..25A 边界电流阻止清空（不确认 NONE）。
    armIO.rollerStatorCurrentAmps = 10.0;
    for (int i = 0; i < 20; i++) {
      tick();
    }
    // 10A >= 5A 清空阈值 → clearSince 重置 → 不清空。
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    assertEquals(SystemState.CORAL_AFTER_SCORE, superstructure.state());
  }

  // ===== Idle 持续保持不故障 =====

  @Test
  void idleHoldsWithoutFault() {
    currentInputs = idleInputs();
    for (int i = 0; i < 100; i++) {
      tick();
    }
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertFalse(superstructure.faultLatched());
  }

  // ===== 禁用 → FAULT + 零输出 =====

  @Test
  void disabledEntersFaultAndStopsOutput() {
    currentInputs = idleInputs();
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    enabled = false;
    currentInputs =
        new SuperstructureInputs(
            false, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false, false, false);
    tick();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(superstructure.faultLatched());
    assertEquals(0.0, elevatorIO.appliedVolts, 1e-9);
    assertEquals(0.0, armIO.appliedVolts, 1e-9);
    assertEquals(0.0, intakeIO.appliedVolts, 1e-9);
  }

  // ===== 机构断连 → FAULT =====

  @Test
  void mechanismDisconnectEntersFault() {
    currentInputs = idleInputs();
    tick();
    armIO.connected = false;
    tick();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(superstructure.faultLatched());
    assertEquals(0.0, armIO.appliedVolts, 1e-9);
  }

  // ===== SimIO 代表性路径：官方 DS/SimHooks 推进 Phoenix 真实 CAN 时序 =====

  // 用官方 DriverStationSim + SimHooks 使能并推进 10ms+厂商时间，测共享配置→请求→官方电压→结构反馈链。
  // 按 spec 容差：电梯 .03m/.05m/s、arm .1rad/.1rad/s、intake 7°(.122rad)/.1rad/s，连续稳定 .15s。
  // 校准未完成时 ArmIOSim 不推进物理（禁用推进至校准完成），用有效反馈断言初始 π。
  // RT ground intake 到 CORAL_GROUND_INTAKE 稳定 .15s 即结束，断言未 FAULT。设备在 finally close。
  // follower 停止验证移至 elevator 同包测试（访问 protected follower）。
  @Test
  void simIOCalibratesToPiThenGroundIntakeStableNoFault() {
    SimHooks.resumeTiming();
    enableDriverStation(true);
    var simElevatorIO = new ElevatorIOSim(ElevatorConfig.combatA());
    var simArmIO = new ArmIOSim(ArmConfig.combatA());
    var simIntakeIO = new IntakeIOSim(IntakeConfig.combatA());
    var simElevator =
        new Elevator(simElevatorIO, ElevatorConfig.combatA(), Timer::getTimestamp, () -> true);
    var simArm = new Arm(simArmIO, ArmConfig.combatA(), Timer::getTimestamp, () -> true);
    var simIntake =
        new Intake(simIntakeIO, IntakeConfig.combatA(), Timer::getTimestamp, () -> true);
    var sim =
        new Superstructure(
            simElevator,
            simArm,
            simIntake,
            Timer::getTimestamp,
            () -> new Pose2d(0.5, 0.5, Rotation2d.ZERO),
            () -> true,
            () -> true,
            () -> FieldConstants.BLUE_REEF_CENTER);
    var idleSimInputs =
        new SuperstructureInputs(
            true, true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false, false);
    var rtSimInputs =
        new SuperstructureInputs(
            true, true, false, false, true, false, false, false, false, false, false, false, false,
            false, false, false, false);
    try {
      // 阶段 1：Idle 推进至校准完成，用有效反馈断言初始 π。
      // ArmIOSim 校准未完成时不推进物理；校准后 arm 从 π 向 DOWN(0) 移动，故取首个 >2.0 的有效读数。
      double initialArmRad = Double.NaN;
      for (int i = 0; i < 30; i++) {
        enableDriverStation(true);
        Timer.delay(Constants.LOOP_PERIOD_SECONDS);
        simElevator.readInputs();
        simArm.readInputs();
        simIntake.readInputs();
        if (Double.isNaN(initialArmRad) && simArm.positionRad() > 2.0) {
          initialArmRad = simArm.positionRad();
        }
        sim.update(idleSimInputs);
        if (!Double.isNaN(initialArmRad)) {
          break;
        }
      }
      assertEquals(
          Math.PI,
          initialArmRad,
          0.3,
          "Initial arm angle should be ~PI after calibration, got " + initialArmRad);
      // 阶段 2：使能 RT → CORAL_GROUND_INTAKE，达到稳定 .15s 即结束，断言未 FAULT。
      double stableStart = -1;
      double elevatorTarget = 0;
      double armTarget = 0;
      double intakeTarget = 0;
      double maxEErr = 0;
      double maxAErr = 0;
      double maxIErr = 0;
      boolean reachedGroundIntake = false;
      for (int i = 0; i < 400; i++) {
        enableDriverStation(true);
        Timer.delay(Constants.LOOP_PERIOD_SECONDS);
        simElevator.readInputs();
        simArm.readInputs();
        simIntake.readInputs();
        sim.update(rtSimInputs);
        if (!reachedGroundIntake && sim.state() == SystemState.CORAL_GROUND_INTAKE) {
          reachedGroundIntake = true;
        }
        elevatorTarget = sim.stageTarget().elevatorMeters();
        armTarget = sim.stageTarget().armRad();
        intakeTarget = sim.stageTarget().intakeRad();
        double eErr = Math.abs(simElevator.positionMeters() - elevatorTarget);
        double eVel = Math.abs(simElevator.velocityMps());
        double aErr = Math.abs(simArm.positionRad() - armTarget);
        double aVel = Math.abs(simArm.velocityRadS());
        double iErr = Math.abs(simIntake.positionRad() - intakeTarget);
        double iVel = Math.abs(simIntake.velocityRadS());
        maxEErr = Math.max(maxEErr, eErr);
        maxAErr = Math.max(maxAErr, aErr);
        maxIErr = Math.max(maxIErr, iErr);
        boolean stable =
            eErr < 0.03 && eVel < 0.05 && aErr < 0.1 && aVel < 0.1 && iErr < 0.122 && iVel < 0.1;
        if (stable && stableStart < 0) {
          stableStart = Timer.getTimestamp();
        } else if (!stable) {
          stableStart = -1;
        }
        // 达到 CORAL_GROUND_INTAKE 稳定 .15s 即结束。
        if (stableStart > 0 && Timer.getTimestamp() - stableStart >= 0.15 - 1e-9) {
          break;
        }
      }
      assertTrue(reachedGroundIntake, "Should reach CORAL_GROUND_INTAKE");
      assertEquals(SystemState.CORAL_GROUND_INTAKE, sim.state());
      // 电梯到达目标并稳定。
      assertEquals(
          elevatorTarget,
          simElevator.positionMeters(),
          0.03,
          "Elevator position err="
              + (simElevator.positionMeters() - elevatorTarget)
              + " maxErr="
              + maxEErr);
      assertTrue(Math.abs(simElevator.velocityMps()) < 0.05, "Elevator velocity stable");
      // arm 到达目标并稳定。
      assertEquals(
          armTarget,
          simArm.positionRad(),
          0.1,
          "Arm position err=" + (simArm.positionRad() - armTarget) + " maxErr=" + maxAErr);
      assertTrue(Math.abs(simArm.velocityRadS()) < 0.1, "Arm velocity stable");
      // intake 到达目标并稳定。
      assertEquals(
          intakeTarget,
          simIntake.positionRad(),
          0.122,
          "Intake position err=" + (simIntake.positionRad() - intakeTarget) + " maxErr=" + maxIErr);
      assertTrue(Math.abs(simIntake.velocityRadS()) < 0.1, "Intake velocity stable");
      // 连续稳定 .15s（15 周期）。
      assertTrue(stableStart > 0, "Mechanisms never reached stable state");
      assertTrue(
          Timer.getTimestamp() - stableStart >= 0.15 - 1e-9,
          "Mechanisms did not stay stable for 0.15s, stableDuration="
              + (Timer.getTimestamp() - stableStart));
      // 未故障（物料超时 2s 未触发，因为 .15s 稳定在 2s 内达成）。
      assertFalse(sim.faultLatched(), "Ground intake stable should not fault");
      assertNotEquals(SystemState.FAULT_LATCHED, sim.state());
    } finally {
      simElevator.close();
      simArm.close();
      simIntake.close();
      enableDriverStation(false);
      SimHooks.pauseTiming();
    }
  }

  // 持续空载 RT（无 linebreak 入料）20s 必然物料超时 → FAULT_LATCHED（MATERIAL_TIMEOUT）。
  // 不能在 FAULT 后的静止姿态算动作通过：断言状态是 FAULT_LATCHED 而非 GROUND_INTAKE，且输出为零。
  @Test
  void simIOGroundIntakeNoLoadTimesOutAsMaterialTimeout() {
    SimHooks.resumeTiming();
    enableDriverStation(true);
    var simElevatorIO = new ElevatorIOSim(ElevatorConfig.combatA());
    var simArmIO = new ArmIOSim(ArmConfig.combatA());
    var simIntakeIO = new IntakeIOSim(IntakeConfig.combatA());
    var simElevator =
        new Elevator(simElevatorIO, ElevatorConfig.combatA(), Timer::getTimestamp, () -> true);
    var simArm = new Arm(simArmIO, ArmConfig.combatA(), Timer::getTimestamp, () -> true);
    var simIntake =
        new Intake(simIntakeIO, IntakeConfig.combatA(), Timer::getTimestamp, () -> true);
    var sim =
        new Superstructure(
            simElevator,
            simArm,
            simIntake,
            Timer::getTimestamp,
            () -> new Pose2d(0.5, 0.5, Rotation2d.ZERO),
            () -> true,
            () -> true,
            () -> FieldConstants.BLUE_REEF_CENTER);
    // RT held，无 linebreak（默认 true=无料）→ 持续空载摄入。
    var simInputs =
        new SuperstructureInputs(
            true, true, false, false, true, false, false, false, false, false, false, false, false,
            false, false, false, false);
    try {
      for (int i = 0; i < 1100; i++) {
        enableDriverStation(true);
        Timer.delay(Constants.LOOP_PERIOD_SECONDS);
        simElevator.readInputs();
        simArm.readInputs();
        simIntake.readInputs();
        sim.update(simInputs);
        if (sim.faultLatched()) {
          break;
        }
      }
      // 持续空载 RT 必然物料超时 → FAULT_LATCHED。
      assertEquals(SystemState.FAULT_LATCHED, sim.state());
      assertTrue(sim.faultLatched());
      assertEquals(Superstructure.FaultReason.MATERIAL_TIMEOUT, sim.faultReason());
      // FAULT 后静止姿态不算动作通过：不在 GROUND_INTAKE，输出为零。
      // 再 delay+readInputs+update 两次让 stop 电压在 SimState 真正发布后读取。
      assertNotEquals(SystemState.CORAL_GROUND_INTAKE, sim.state());
      for (int j = 0; j < 2; j++) {
        enableDriverStation(true);
        Timer.delay(Constants.LOOP_PERIOD_SECONDS);
        simElevator.readInputs();
        simArm.readInputs();
        simIntake.readInputs();
        sim.update(simInputs);
      }
      var eInputs = new ElevatorIO.ElevatorIOInputs();
      simElevatorIO.updateInputs(eInputs);
      assertEquals(0.0, eInputs.appliedVolts, 0.5, "Elevator output near zero after fault");
      var aInputs = new ArmIO.ArmIOInputs();
      simArmIO.updateInputs(aInputs);
      assertEquals(0.0, aInputs.appliedVolts, 0.5, "Arm pivot output near zero after fault");
      assertEquals(0.0, aInputs.rollerAppliedVolts, 0.5, "Arm roller output near zero after fault");
      // intake roller：Subsystem 已停（requestedRoller=OFF），设备电压信号在 sim 有滞后，验子系统状态。
      assertEquals(
          Intake.RollerState.OFF, simIntake.requestedRoller(), "Intake roller stopped after fault");
    } finally {
      simElevator.close();
      simArm.close();
      simIntake.close();
      enableDriverStation(false);
      SimHooks.pauseTiming();
    }
  }

  // 反例：负 kP（方向错误）导致电梯远离目标，证明测试未绕过 Phoenix 控制链。
  @Test
  void simIOWrongKpMovesElevatorWrongDirection() {
    SimHooks.resumeTiming();
    enableDriverStation(true);
    // 构造 kP 为负的配置（方向错误）。
    var wrongConfig =
        new ElevatorConfig(
            13,
            14,
            0.03,
            0.05,
            0.15,
            4.0,
            "KrakenX60Foc",
            2,
            10.0,
            0.01905,
            4.0,
            0.0,
            1.397,
            true,
            0.37,
            -70.0,
            3.0,
            14.0,
            60.0,
            40.0,
            false);
    var simElevatorIO = new ElevatorIOSim(wrongConfig);
    var simElevator = new Elevator(simElevatorIO, wrongConfig, Timer::getTimestamp, () -> true);
    var simArm =
        new Arm(
            new ArmIOSim(ArmConfig.combatA()),
            ArmConfig.combatA(),
            Timer::getTimestamp,
            () -> true);
    var simIntake =
        new Intake(
            new IntakeIOSim(IntakeConfig.combatA()),
            IntakeConfig.combatA(),
            Timer::getTimestamp,
            () -> true);
    var sim =
        new Superstructure(
            simElevator,
            simArm,
            simIntake,
            Timer::getTimestamp,
            () -> new Pose2d(0.5, 0.5, Rotation2d.ZERO),
            () -> true,
            () -> true,
            () -> FieldConstants.BLUE_REEF_CENTER);
    try {
      // RT 取料请求：startup Idle 目标 DOWN≈0.0127，pos0 已在容差内不产生有效运动；
      // 改用 RT 地面摄入使电梯目标 PRE_HANDOFF 明显 >0，再验证负 kP 阻止到位。
      var rtSimInputs =
          new SuperstructureInputs(
              true, true, false, false, true, false, false, false, false, false, false, false,
              false, false, false, false, false);
      enableDriverStation(true);
      Timer.delay(Constants.LOOP_PERIOD_SECONDS);
      simElevator.readInputs();
      simArm.readInputs();
      simIntake.readInputs();
      sim.update(rtSimInputs);
      double target = sim.stageTarget().elevatorMeters();
      assertTrue(
          target > 0.1, "Ground intake elevator target should be significantly > 0, got " + target);
      for (int i = 0; i < 150; i++) {
        enableDriverStation(true);
        Timer.delay(Constants.LOOP_PERIOD_SECONDS);
        simElevator.readInputs();
        simArm.readInputs();
        simIntake.readInputs();
        sim.update(rtSimInputs);
      }
      // 负 kP 导致电梯不向 PRE_HANDOFF 运动，或远离。
      // 有意义的误差阈值：与目标偏差超过 0.03m，证明方向错误阻止到位。
      assertTrue(
          Math.abs(simElevator.positionMeters() - target) > 0.03,
          "Wrong kP should prevent reaching target, pos=" + simElevator.positionMeters());
    } finally {
      simElevator.close();
      simArm.close();
      simIntake.close();
      enableDriverStation(false);
      SimHooks.pauseTiming();
    }
  }

  private static void enableDriverStation(boolean enabled) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  // ===== B 取消 =====

  @Test
  void bRisingCancelsToIdle() {
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    // B edge → CANCEL。
    currentInputs =
        inputs(
            false, false, true, false, false, true, false, false, false, false, false, false, false,
            false, true);
    tick();
    assertEquals(SystemState.CANCEL, superstructure.state());
    // 清除边沿，CANCEL 到点 → IDLE。
    currentInputs = idleInputs();
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 30);
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
  }

  // ===== AlgaeScoreTarget Dpad 选择 =====

  @Test
  void dpadLeftSelectsProcessorDpadRightSelectsBarge() {
    // 切 Algae 模式。
    currentInputs =
        inputs(
            false, false, false, false, false, false, true, false, false, false, false, false, true,
            false, false);
    tick();
    assertEquals(Mode.ALGAE, superstructure.mode());
    // DpadLeft → Processor。
    currentInputs =
        new SuperstructureInputs(
            true, true, false, false, false, false, false, false, false, false, false, false, true,
            false, false, false, false);
    tick();
    assertEquals(AlgaeScoreTarget.PROCESSOR, superstructure.algaeScoreTarget());
    // DpadRight → Barge。
    currentInputs =
        new SuperstructureInputs(
            true, true, false, false, false, false, false, false, false, false, false, false, false,
            true, false, false, false);
    tick();
    assertEquals(AlgaeScoreTarget.BARGE, superstructure.algaeScoreTarget());
  }

  // ===== Back 切侧 SIDE_CHANGE =====

  @Test
  void backRisingStartsSideChange() {
    currentInputs = idleInputs();
    tick();
    assertEquals(ArmSide.LEFT, superstructure.side());
    currentInputs =
        new SuperstructureInputs(
            true, true, false, false, false, false, false, false, false, true, false, false, false,
            false, false, true, false);
    tick();
    assertEquals(SystemState.SIDE_CHANGE, superstructure.state());
    // 清除边沿，SIDE_CHANGE 子阶段推进：CURRENT_SAFE → UP → NEW_SAFE → IDLE。
    currentInputs = idleInputs();
    runUntil(() -> superstructure.side() == ArmSide.RIGHT, 100);
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 100);
    assertEquals(ArmSide.RIGHT, superstructure.side());
  }

  // ===== Dpad 动作中改选：停止送料、安全回收→到点提交 pending→旧键全松后接受新请求 =====

  // 取得 CORAL_ARM（RT 地面摄入→转运）并释放 RT、清除动作完成标记。
  private void reachCoralArmAndClearCompleted() {
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    intakeIO.linebreak = false;
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 30);
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    currentInputs = idleInputs();
    tick();
    tick();
  }

  // L4 PREPARE 期间持 LT 按 Down：CANCEL、旧 L4 保持到回收完成、随后 L2 提交、LT 仍按住不重启、松后新 LT 才 L2 PREPARE。
  @Test
  void dpadReselectDuringL4PrepareTriggersCancelThenL2() {
    reachCoralArmAndClearCompleted();
    // LT + L4(默认) → PREPARE_SCORE。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    assertEquals(SuperstructureState.CoralLevel.L4, superstructure.coralLevel());
    // 持 LT 按 Down(L2) → CANCEL（不同目标触发回收）。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, true, false, false, false,
            false, false);
    tick();
    assertEquals(SystemState.CANCEL, superstructure.state());
    // 旧 L4 保持到回收完成（pending L2 未提交）。
    assertEquals(SuperstructureState.CoralLevel.L4, superstructure.coralLevel());
    // CANCEL 到点 → IDLE，L2 提交，actionCompleted 标记。
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 100);
    assertEquals(SuperstructureState.CoralLevel.L2, superstructure.coralLevel());
    assertTrue(superstructure.isActionCompleted());
    // LT 仍按住 → 不重启（blockedByActionCompleted）。
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    // 松 LT → actionCompleted 清除。
    currentInputs = idleInputs();
    tick();
    assertFalse(superstructure.isActionCompleted());
    // 新按 LT → L2 PREPARE。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    assertEquals(SuperstructureState.CoralLevel.L2, superstructure.coralLevel());
  }

  // ===== Y 持续到 PRE_TRANSFER/HANDOFF：观测有效(送料模式)+到位再确认转运 =====

  @Test
  void yHeldReachesPreTransferAndHandoff() {
    // Y held → SOURCE_INTAKE。
    currentInputs =
        inputs(
            false, false, false, false, false, false, true, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_SOURCE_INTAKE, superstructure.state());
    // linebreak=false（hasCoral）+ 观测有效 → PRE_TRANSFER。
    intakeIO.linebreak = false;
    runUntil(() -> superstructure.state() == SystemState.CORAL_PRE_TRANSFER, 20);
    assertEquals(SystemState.CORAL_PRE_TRANSFER, superstructure.state());
    assertEquals(HeldPiece.CORAL_INTAKE, superstructure.heldPiece());
    // PRE_TRANSFER 到点 → HANDOFF（Y 按住）。
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 20);
    assertEquals(SystemState.CORAL_HANDOFF, superstructure.state());
    // arm 25A + 到位 + 观测有效 → CORAL_ARM。
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
  }

  // ===== L1 PRE_TROUGH + RB → TROUGH =====

  @Test
  void l1PreTroughPlusRbEntersTrough() {
    reachCoralArmAndClearCompleted();
    // 选 L1 + LT → REVERSE_HANDOFF。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, true, false,
            false, false);
    tick();
    tick();
    assertEquals(SystemState.CORAL_REVERSE_HANDOFF, superstructure.state());
    // intake.hasCoral → CORAL_INTAKE + PRE_TROUGH。
    intakeIO.linebreak = false;
    runUntil(() -> superstructure.state() == SystemState.CORAL_PRE_TROUGH, 20);
    assertEquals(HeldPiece.CORAL_INTAKE, superstructure.heldPiece());
    // PRE_TROUGH 到点 + RB → TROUGH。
    snapToStageTarget();
    currentInputs =
        inputs(
            true, true, false, false, false, false, false, false, false, false, false, true, false,
            false, false);
    runUntil(() -> superstructure.state() == SystemState.CORAL_TROUGH, 30);
    assertEquals(SystemState.CORAL_TROUGH, superstructure.state());
    // 松 RB → IDLE（停止送料，归属保留）。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, true, false,
            false, false);
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertFalse(arm.lastRoller().isFeeding(), "Trough roller should stop feeding after RB release");
  }

  // ===== AFTER_SCORE 松 RB 当周期停止送料并回收 =====

  @Test
  void afterScoreReleaseRbStopsFeedingAndRecovers() {
    reachCoralArmAndClearCompleted();
    // LT + L4 → PREPARE_SCORE。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    // RB → START → PLACE → AFTER。
    snapToStageTarget();
    currentInputs =
        inputs(
            true, true, false, false, false, false, false, false, false, false, false, false, false,
            false, false);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_AFTER_SCORE, 30);
    assertEquals(SystemState.CORAL_AFTER_SCORE, superstructure.state());
    // 松 RB 当周期停止送料并回收。
    snapToStageTarget();
    currentInputs = idleInputs();
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertFalse(arm.lastRoller().isFeeding(), "Arm roller should stop feeding after RB release");
    // 归属保留。
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
  }

  // ===== 启动待机：首次使能无机构动作时 arm 保持 UP =====

  @Test
  void startupIdleKeepsArmUp() {
    currentInputs = idleInputs();
    tick();
    assertTrue(superstructure.startupIdle());
    // arm 目标 = UP (π)，不是 DOWN (0)。
    assertEquals(Math.PI, superstructure.stageTarget().armRad(), 1e-6);
    // 电梯目标 ≈ DOWN（forward 表 margin 使 min 略高于 0，但远低于 PRE_HANDOFF=0.9144）。
    assertTrue(superstructure.stageTarget().elevatorMeters() < 0.05);
    // 持续 tick 仍保持 UP。
    for (int i = 0; i < 50; i++) {
      tick();
    }
    assertTrue(superstructure.startupIdle());
    assertEquals(Math.PI, superstructure.stageTarget().armRad(), 1e-6);
  }

  @Test
  void startupIdleClearsOnFirstAction() {
    currentInputs = idleInputs();
    tick();
    assertTrue(superstructure.startupIdle());
    // RT → GROUND_INTAKE（有效机构动作）→ startupIdle 清除。
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertFalse(superstructure.startupIdle());
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    // 回 Idle 后 arm 目标 = DOWN（原状态机）。
    currentInputs = idleInputs();
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertEquals(0.0, superstructure.stageTarget().armRad(), 1e-6);
  }

  // ===== 手动侧覆盖消费：Back → SIDE_CHANGE → 完成 → PREPARE_SCORE 消费覆盖 =====

  @Test
  void manualSideOverrideConsumedOnScoringStart() {
    reachCoralArmAndClearCompleted();
    // Back → SIDE_CHANGE → 切到 RIGHT。
    currentInputs =
        new SuperstructureInputs(
            true, true, false, false, false, false, false, false, false, true, false, false, false,
            false, false, true, false);
    tick();
    assertEquals(SystemState.SIDE_CHANGE, superstructure.state());
    currentInputs = idleInputs();
    runUntil(() -> superstructure.side() == ArmSide.RIGHT, 100);
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 100);
    assertEquals(ArmSide.RIGHT, superstructure.side());
    // SIDE_CHANGE 完成时 markActionCompleted：补一个全松 tick 清除完成门，再按 LT。
    currentInputs = idleInputs();
    tick();
    assertFalse(superstructure.isActionCompleted());
    // LT + L4 → PREPARE_SCORE：消费手动覆盖，用 RIGHT 手动侧而非自动选。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    assertEquals(ArmSide.RIGHT, superstructure.side());
    // 覆盖已消费：B 取消回 Idle，全松后再 LT 自动选侧（pose(0.5,0.5) 近 LEFT）。
    currentInputs =
        inputs(
            true, false, false, false, true, false, false, false, false, false, false, false, false,
            false, true);
    tick();
    assertEquals(SystemState.CANCEL, superstructure.state());
    currentInputs = idleInputs();
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 100);
    tick();
    assertFalse(superstructure.isActionCompleted());
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    assertEquals(ArmSide.LEFT, superstructure.side());
  }

  // ===== L2 PLACE 清空后等待净空不误超时 =====

  @Test
  void l2PlaceClearThenWaitDistanceNoFalseTimeout() {
    reachCoralArmAndClearCompleted();
    // 近 reef 位姿：蓝中心 Y−1.4，yaw0（放置距离门 1.524 未达，PLACE 等待）。
    double reefX = FieldConstants.BLUE_REEF_CENTER.getX();
    double reefY = FieldConstants.BLUE_REEF_CENTER.getY();
    testPose = new Pose2d(reefX, reefY - 1.4, Rotation2d.ZERO);
    // 选 L2 + LT → PREPARE_SCORE。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, true, false, false, false,
            false, false);
    tick();
    assertEquals(SuperstructureState.CoralLevel.L2, superstructure.coralLevel());
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    // RB → START → PLACE。
    snapToStageTarget();
    currentInputs =
        inputs(
            true, true, false, false, false, false, false, false, false, false, false, false, false,
            false, false);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    snapToStageTarget();
    assertEquals(SystemState.CORAL_PLACE_SCORE, superstructure.state());
    // PLACE 到点：L2 roller = SLOW_OUT。低电流 + hasObject=false 清空归属与物料计时。
    armIO.rollerStatorCurrentAmps = 0.0;
    for (int i = 0; i < 20; i++) {
      tick();
    }
    assertFalse(superstructure.faultLatched(), "Should not fault after material cleared");
    // 近 reef 维持 >3s：放置距离门未达，PLACE 等待；机构已到位，可运动时间不超时。
    snapToStageTarget();
    clock.now += 3.5;
    tick();
    assertFalse(superstructure.faultLatched(), "Should not fault during placement distance wait");
    assertEquals(SystemState.CORAL_PLACE_SCORE, superstructure.state());
    // 改远 pose → 放置距离门达成 → AFTER。
    testPose = new Pose2d(0.5, 0.5, Rotation2d.ZERO);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_AFTER_SCORE, 30);
    assertEquals(SystemState.CORAL_AFTER_SCORE, superstructure.state());
  }

  // ===== reef 净空钳制范围：L1 不受影响 =====

  @Test
  void reefClampNotActiveForL1() {
    reachCoralArmAndClearCompleted();
    // 选 L1 + LT → REVERSE_HANDOFF（非 reef-aware）。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, true, false,
            false, false);
    tick();
    tick();
    assertEquals(SystemState.CORAL_REVERSE_HANDOFF, superstructure.state());
    // reefClampActive 应为 false（L1 不受 reef 钳制）。
    assertFalse(superstructure.reefClampActive());
  }

  @Test
  void reefClampNotActiveForAlgae() {
    // X 切 Algae → Y 取料。
    currentInputs =
        inputs(
            false, false, false, false, false, false, true, false, false, false, false, false, true,
            false, false);
    tick();
    assertEquals(Mode.ALGAE, superstructure.mode());
    currentInputs =
        new SuperstructureInputs(
            true, true, false, false, false, false, false, false, true, false, true, false, false,
            false, false, false, false);
    tick();
    assertEquals(SystemState.ALGAE_PRE_GET, superstructure.state());
    assertFalse(superstructure.reefClampActive());
  }

  // ===== 协调：侧锁定保持、定位等待/恢复、stopAll 保留上下文、首待机禁用恢复 =====

  @Test
  void prepareSideLockHeldThroughStartPlaceAfterPoseChange() {
    reachCoralArmAndClearCompleted();
    // 近 reef 左侧 pose → PREPARE 锁定 LEFT。
    double reefX = FieldConstants.BLUE_REEF_CENTER.getX();
    double reefY = FieldConstants.BLUE_REEF_CENTER.getY();
    testPose = new Pose2d(reefX, reefY - 2, Rotation2d.ZERO);
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    assertEquals(ReefStrategy.ReefSide.LEFT, superstructure.lockedReefSide());
    // 换到右侧 pose：已锁定不重选，START/PLACE 仍用 LEFT。
    testPose = new Pose2d(reefX, reefY + 2, Rotation2d.ZERO);
    snapToStageTarget();
    currentInputs =
        inputs(
            true, true, false, false, false, false, false, false, false, false, false, false, false,
            false, false);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    assertEquals(ReefStrategy.ReefSide.LEFT, superstructure.lockedReefSide());
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    assertEquals(ReefStrategy.ReefSide.LEFT, superstructure.lockedReefSide());
  }

  @Test
  void localizationWaitPausesTimerThenFaultsOnResumeWithBrokenArm() {
    reachCoralArmAndClearCompleted();
    // LT → PREPARE_SCORE（远 pose，reef 不钳制 arm）。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    snapToStageTarget();
    // 定位失效：冻结三机构。把 arm 移到错误位置（模拟坏 arm）。
    testPrecise = false;
    armIO.positionRad = superstructure.stageTarget().armRad() + 1.0;
    armIO.velocityRadS = 0;
    // 等待 5s：timer 暂停，不 fault。
    clock.now += 5.0;
    tick();
    assertFalse(superstructure.faultLatched(), "Should not fault during localization wait");
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    // 定位恢复：arm 仍在错误位置，timer 恢复累计，3s 后 ARM fault。
    testPrecise = true;
    clock.now += 3.1;
    tick();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertEquals(Superstructure.FaultReason.MOTION_TIMEOUT_ARM, superstructure.faultReason());
  }

  // ===== 定位等待：入口记三轴 effective 快照，实测变化仍追随快照；恢复后旧 lock 不变 =====

  @Test
  void localizationWaitFreezesEffectiveAtEntrySnapshot() {
    reachCoralArmAndClearCompleted();
    // 远 pose → LT L4 PREPARE_SCORE，snap 到点建立 effective。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    snapToStageTarget();
    tick();
    // 入口快照期望 = snap 到点后的实测三轴（= stageTarget）。
    double snapElev = elevatorIO.positionMeters;
    double snapArm = armIO.positionRad;
    double snapIntake = intakeIO.positionRad;
    // 定位失效 → 等待开始，入口记三轴 effective 快照。
    testPrecise = false;
    tick();
    assertFalse(superstructure.ready(), "ready should be false during localization wait");
    // 改变三轴读数远离快照。
    elevatorIO.positionMeters = snapElev + 0.4;
    elevatorIO.velocityMps = 0;
    armIO.positionRad = snapArm + 0.8;
    armIO.velocityRadS = 0;
    intakeIO.positionRad = snapIntake + 0.3;
    intakeIO.velocityRadS = 0;
    tick();
    // 等待期间：roller OFF、ready false、effective 仍等入口快照（不追随实测）。
    assertFalse(superstructure.ready());
    assertEquals(Arm.RollerState.OFF, arm.lastRoller());
    assertEquals(snapElev, superstructure.currentEffective().elevatorMeters(), 1e-9);
    assertEquals(snapArm, superstructure.currentEffective().armRad(), 1e-9);
    assertEquals(snapIntake, superstructure.currentEffective().intakeRad(), 1e-9);
    // 恢复定位：旧 lock 不变。
    ReefStrategy.ReefSide oldLock = superstructure.lockedReefSide();
    testPrecise = true;
    tick();
    assertEquals(oldLock, superstructure.lockedReefSide());
  }

  @Test
  void stopAllPreservesReefClampContext() {
    currentInputs = idleInputs();
    tick();
    assertTrue(superstructure.startupIdle());
    reachCoralArmAndClearCompleted();
    // LT → PREPARE_SCORE：reefClampActive=true。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    assertTrue(superstructure.reefClampActive());
    // stopAll（命令 end）：保留 reef 上下文供恢复后安全回收。
    superstructure.stopAll();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(
        superstructure.reefClampActive(),
        "stopAll should preserve reefClampActive for safe recovery");
  }

  @Test
  void startupIdlePreservedAcrossDisableRecovery() {
    currentInputs = idleInputs();
    tick();
    assertTrue(superstructure.startupIdle());
    assertEquals(Math.PI, superstructure.stageTarget().armRad(), 1e-6);
    // 禁用 → FAULT（enterFault 保留 startupIdle）。
    enabled = false;
    currentInputs =
        new SuperstructureInputs(
            false, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false, false, false);
    tick();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    // 恢复：键全松+使能清 faultLatched，新请求恢复 Idle。
    enabled = true;
    currentInputs = idleInputs();
    tick();
    assertFalse(superstructure.faultLatched());
    currentInputs =
        inputs(
            false, false, true, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertTrue(superstructure.startupIdle(), "startupIdle should survive disable/recovery");
    assertEquals(Math.PI, superstructure.stageTarget().armRad(), 1e-6);
  }

  // ===== L3 PLACE 清料：到位 SLOW_OUT → 清空 heldPiece → 近 reef 等距离门 → AFTER → 不重复清空 → IDLE =====

  @Test
  void l3PlaceClearsThenAfterCompletesWithoutReClear() {
    reachCoralArmAndClearCompleted();
    // 近 reef 位姿：L3 放置距离门未达。
    double reefX = FieldConstants.BLUE_REEF_CENTER.getX();
    double reefY = FieldConstants.BLUE_REEF_CENTER.getY();
    testPose = new Pose2d(reefX, reefY - 1.4, Rotation2d.ZERO);
    // 选 L3 + LT → PREPARE_SCORE。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, true, false, false,
            false, false);
    tick();
    assertEquals(SuperstructureState.CoralLevel.L3, superstructure.coralLevel());
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    // RB → START → PLACE。
    snapToStageTarget();
    currentInputs =
        inputs(
            true, true, false, false, false, false, false, false, false, false, false, false, false,
            false, false);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    snapToStageTarget();
    assertEquals(SystemState.CORAL_PLACE_SCORE, superstructure.state());
    // L3 PLACE 到点：roller SLOW_OUT。低电流 + hasObject=false → 清空 heldPiece。
    armIO.rollerStatorCurrentAmps = 0.0;
    runUntil(() -> superstructure.heldPiece() == HeldPiece.NONE, 30);
    assertEquals(HeldPiece.NONE, superstructure.heldPiece());
    // 已清空：roller OFF，近 reef 仍等待距离门，不超时。
    assertFalse(arm.lastRoller().isFeeding(), "Roller should stop after clearing");
    assertEquals(SystemState.CORAL_PLACE_SCORE, superstructure.state());
    assertFalse(superstructure.faultLatched(), "Should not fault after clearing in PLACE");
    // 改远 pose → 放置距离门达成 → AFTER。
    testPose = new Pose2d(0.5, 0.5, Rotation2d.ZERO);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_AFTER_SCORE, 30);
    assertEquals(SystemState.CORAL_AFTER_SCORE, superstructure.state());
    // 已在 PLACE 清空：AFTER 不重复要求新清空样本，等 ready 后结束。
    assertEquals(HeldPiece.NONE, superstructure.heldPiece());
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 30);
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    // 旧按键仍按住（LT+RB）不重启取料（actionCompleted 阻塞）。
    assertTrue(superstructure.isActionCompleted());
  }

  // ===== AFTER 持料时立即出料，不等回收到位 =====

  @Test
  void afterScoreRollerStartsBeforeReady() {
    reachCoralArmAndClearCompleted();
    // LT + L4 → PREPARE → START → PLACE → AFTER。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, false, false,
            false, false, false);
    tick();
    snapToStageTarget();
    currentInputs =
        inputs(
            true, true, false, false, false, false, false, false, false, false, false, false, false,
            false, false);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_AFTER_SCORE, 30);
    assertEquals(SystemState.CORAL_AFTER_SCORE, superstructure.state());
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    // 不 snap 到 AFTER 目标：机构仍在 PLACE 位置，ready=false。
    // AFTER 持料时立即出料（SLOW_OUT），不等回收到位。
    assertFalse(superstructure.ready(), "Should not be ready before snapping to AFTER target");
    assertEquals(
        Arm.RollerState.SLOW_OUT,
        arm.lastRoller(),
        "AFTER roller should be SLOW_OUT immediately, before ready");
    // 低电流 → 清空归属；清空后滚筒 OFF，但仍留在 AFTER 等 ready（手动 tick，不用每 tick snap 的 runUntil）。
    armIO.rollerStatorCurrentAmps = 0.0;
    for (int i = 0; i < 20; i++) {
      tick();
    }
    assertEquals(
        HeldPiece.NONE, superstructure.heldPiece(), "Held piece should clear on low current");
    assertEquals(
        SystemState.CORAL_AFTER_SCORE, superstructure.state(), "Should stay AFTER until ready");
    assertFalse(arm.lastRoller().isFeeding(), "Roller should stop after clearing");
    // snap 到 AFTER 目标并推进到 Idle，验证完成。
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 30);
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
  }

  // ===== L3 PLACE 未到位滚筒 OFF；到位后 SLOW_OUT（距离门保持 PLACE） =====

  @Test
  void l3PlaceRollerOffBeforeReadyThenSlowOut() {
    reachCoralArmAndClearCompleted();
    // 近 reef 位姿：L3 放置距离门未达，PLACE 到位后仍等待。
    double reefX = FieldConstants.BLUE_REEF_CENTER.getX();
    double reefY = FieldConstants.BLUE_REEF_CENTER.getY();
    testPose = new Pose2d(reefX, reefY - 1.4, Rotation2d.ZERO);
    // 选 L3 + LT → PREPARE_SCORE。
    currentInputs =
        inputs(
            true, false, false, false, false, false, false, false, false, false, true, false, false,
            false, false);
    tick();
    assertEquals(SuperstructureState.CoralLevel.L3, superstructure.coralLevel());
    snapToStageTarget();
    currentInputs =
        inputs(
            true, true, false, false, false, false, false, false, false, false, false, false, false,
            false, false);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    assertEquals(SystemState.CORAL_PLACE_SCORE, superstructure.state());
    // PLACE 未 snap 到点：ready=false，滚筒 OFF，不清料。
    assertFalse(superstructure.ready(), "Should not be ready before snapping");
    assertEquals(Arm.RollerState.OFF, arm.lastRoller(), "PLACE roller should be OFF before ready");
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    // snap 到点后等 settle，ready=true → SLOW_OUT（L3 有距离门，PLACE 不转 AFTER）。
    snapToStageTarget();
    runUntil(() -> superstructure.ready(), 30);
    assertEquals(
        Arm.RollerState.SLOW_OUT, arm.lastRoller(), "PLACE roller should be SLOW_OUT after ready");
    assertEquals(
        SystemState.CORAL_PLACE_SCORE,
        superstructure.state(),
        "L3 with distance gate should stay in PLACE");
  }
}
