// 通过真实调度器驱动根图，验证 1778 上层流程：取转放完整路径、L1 与 Algae 分支、确认有料后自动转运、
// 改选回收、故障恢复、清空确认、运动与物料超时、reef 感知与定位等待。
// FakeIO 设置原始传感器，手柄按键经生产绑定和根图转移条件进入流程；另有三条路径用实际 SimIO 确认机构能稳定到位。
package frc.robot.superstructure;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Constants;
import frc.robot.controls.ControlBindings;
import frc.robot.controls.DriverControls;
import frc.robot.controls.DriverIO;
import frc.robot.field.FieldConstants;
import frc.robot.field.ReefGeometry.ReefSide;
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
import frc.robot.superstructure.GameContext.AlgaePickupHeight;
import frc.robot.superstructure.GameContext.AlgaeScoreTarget;
import frc.robot.superstructure.GameContext.ArmSide;
import frc.robot.superstructure.GameContext.CoralLevel;
import frc.robot.superstructure.GameContext.HeldPiece;
import frc.robot.superstructure.GameContext.Mode;
import frc.robot.superstructure.SuperstructureState.SystemState;
import frc.robot.support.FakeArmIO;
import frc.robot.support.FakeElevatorIO;
import frc.robot.support.FakeIntakeIO;
import java.util.EnumSet;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/** 上层根图的行为测试：每个周期推进仿真时间、读输入，再让默认调度器执行根图。 */
class SuperstructureTest {
  /** 手柄上的机构与请求键。 */
  private enum Key {
    LT,
    RB,
    RT,
    A,
    B,
    X,
    Y,
    BACK,
    UP,
    DOWN,
    LEFT,
    RIGHT
  }

  /** 假手柄：测试直接设置按住的键和连接状态。 */
  private static final class Buttons implements DriverIO {
    private final EnumSet<Key> pressed = EnumSet.noneOf(Key.class);
    private boolean connected = true;

    @Override
    public void updateInputs(DriverIOInputs inputs) {
      inputs.connected = connected;
      inputs.lt = pressed.contains(Key.LT);
      inputs.rb = pressed.contains(Key.RB);
      inputs.rt = pressed.contains(Key.RT);
      inputs.a = pressed.contains(Key.A);
      inputs.b = pressed.contains(Key.B);
      inputs.x = pressed.contains(Key.X);
      inputs.y = pressed.contains(Key.Y);
      inputs.back = pressed.contains(Key.BACK);
      inputs.dpadUp = pressed.contains(Key.UP);
      inputs.dpadDown = pressed.contains(Key.DOWN);
      inputs.dpadLeft = pressed.contains(Key.LEFT);
      inputs.dpadRight = pressed.contains(Key.RIGHT);
    }
  }

  private Buttons buttons;
  private DriverControls controls;
  private FakeElevatorIO elevatorIO;
  private FakeArmIO armIO;
  private FakeIntakeIO intakeIO;
  private Elevator elevator;
  private Arm arm;
  private Intake intake;
  private Superstructure superstructure;
  private Command rootGraph;
  // 实际仿真 IO 的引用，供直接读取设备反馈。
  private ElevatorIOSim simElevatorIO;
  private ArmIOSim simArmIO;
  // reef 感知测试参数：默认蓝方、precise、远离 reef 的安全位姿。
  private Pose2d testPose = new Pose2d(0.5, 0.5, Rotation2d.ZERO);
  private boolean testAllianceKnown = true;
  private boolean testPrecise = true;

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
    setMode(RobotMode.TELEOPERATED, false);
    buttons = new Buttons();
    controls = new DriverControls(buttons, () -> Optional.empty());
    elevatorIO = new FakeElevatorIO();
    armIO = new FakeArmIO();
    intakeIO = new FakeIntakeIO();
    elevator =
        new Elevator(
            elevatorIO, ElevatorConfig.combatA(), Timer::getTimestamp, RobotState::isEnabled);
    arm = new Arm(armIO, ArmConfig.combatA(), Timer::getTimestamp, RobotState::isEnabled);
    intake =
        new Intake(intakeIO, IntakeConfig.combatA(), Timer::getTimestamp, RobotState::isEnabled);
    superstructure = buildSuperstructure();
    // 与 RobotContainer 相同：请求绑定在使能前安装。
    var permitted = new Trigger(() -> RobotState.isTeleopEnabled() && controls.connected());
    ControlBindings.installSuperstructureRequests(controls, superstructure, permitted);
    setMode(RobotMode.TELEOPERATED, true);
    startOpMode();
    // 根图的第一个周期是 Idle 的进入周期，这个周期不接受请求。
    tick();
  }

  @AfterEach
  void cleanUp() {
    Scheduler.getDefault().cancelAll();
    setMode(RobotMode.TELEOPERATED, false);
    SimHooks.resumeTiming();
    elevator.close();
    arm.close();
    intake.close();
  }

  private Superstructure buildSuperstructure() {
    return new Superstructure(
        elevator,
        arm,
        intake,
        controls,
        Timer::getTimestamp,
        () -> testPose,
        () -> testAllianceKnown,
        () -> testPrecise,
        () -> FieldConstants.BLUE_REEF_CENTER,
        RobotState::isTeleop);
  }

  // 蓝方 reef 中心正下方的位姿：yOffset 决定到 reef 中心的距离。
  private static Pose2d nearReefPose(double yOffset) {
    return new Pose2d(
        FieldConstants.BLUE_REEF_CENTER.getX(),
        FieldConstants.BLUE_REEF_CENTER.getY() - yOffset,
        Rotation2d.ZERO);
  }

  private static void setMode(RobotMode mode, boolean enabled) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  // 与 RobotOpMode.start 相同：构图后交给默认调度器。
  private void startOpMode() {
    rootGraph = superstructure.buildRootGraph();
    Scheduler.getDefault().schedule(rootGraph);
  }

  // 设置按住的键，未列出的键松开。
  private void keys(Key... pressed) {
    buttons.pressed.clear();
    buttons.pressed.addAll(List.of(pressed));
  }

  // 一个控制周期：推进 20 ms 仿真时间，读输入，再执行调度器。
  private void tick() {
    SimHooks.stepTiming(0.02);
    runCycle();
  }

  private void runCycle() {
    controls.update();
    elevator.readInputs();
    arm.readInputs();
    intake.readInputs();
    Scheduler.getDefault().run();
  }

  private void tick(int cycles) {
    for (int i = 0; i < cycles; i++) {
      tick();
    }
  }

  // 让仿真时钟直接前进 seconds 秒，下一次 tick 时按新时刻判断超时。
  private void elapse(double seconds) {
    SimHooks.stepTiming(seconds);
  }

  // 把三机构姿态设到当前状态的阶段目标。
  private void snapToStageTarget() {
    var target = superstructure.stageTarget();
    elevatorIO.positionMeters = target.elevatorMeters();
    elevatorIO.velocityMps = 0;
    armIO.positionRad = target.armRad();
    armIO.velocityRadS = 0;
    intakeIO.positionRad = target.intakeRad();
    intakeIO.velocityRadS = 0;
  }

  // 推进最多 maxTicks 个周期，每个周期之后把机构摆到阶段目标；条件成立或超时即停。
  private void runUntil(BooleanSupplier done, int maxTicks) {
    for (int i = 0; i < maxTicks; i++) {
      tick();
      if (done.getAsBoolean()) {
        return;
      }
      snapToStageTarget();
    }
  }

  // 保持当前按键，把 arm 电流设为 amps 并推进 ticks 个周期，让 debouncer 稳定。
  private void settleDebouncer(double amps, int ticks) {
    armIO.rollerStatorCurrentAmps = amps;
    tick(ticks);
  }

  // 取得 CORAL_ARM（RT 地面摄入→转运），然后松开 RT 并等动作完成标记清除。
  private void reachCoralArmAndClearCompleted() {
    keys(Key.RT);
    tick();
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    intakeIO.linebreak = false;
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 30);
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    keys();
    tick(2);
  }

  // 从 CORAL_ARM 走到 AFTER_SCORE：LT 准备，RB 启动得分，每步把机构摆到阶段目标。
  private void reachAfterScore() {
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    snapToStageTarget();
    keys(Key.LT, Key.RB);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_AFTER_SCORE, 30);
  }

  // X 切到 Algae 模式，并等根图进入 Algae 的 Idle。
  private void switchToAlgae() {
    keys(Key.X);
    tick(2);
    assertEquals(Mode.ALGAE, superstructure.mode());
  }

  // ===== Coral：地面取料、转运、L1 =====

  @Test
  void coralGroundIntakeToHandoffToIdleCompletePath() {
    // RT 按住 → GROUND_INTAKE。
    keys(Key.RT);
    tick();
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    // linebreak=false（有料）且 intake 放下 → PRE_HANDOFF。
    intakeIO.linebreak = false;
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.CORAL_PRE_HANDOFF, 10);
    assertEquals(SystemState.CORAL_PRE_HANDOFF, superstructure.state());
    // PRE_HANDOFF 到位 → HANDOFF。
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 20);
    assertEquals(SystemState.CORAL_HANDOFF, superstructure.state());
    // arm 25A → 手臂有料 → CORAL_ARM → IDLE。
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    // RT 仍按住：动作完成标记保留到松键。
    assertTrue(superstructure.isActionCompleted());
  }

  // 检测到 Coral 时松开 RT：留在取料状态，放稳确认后自动转运，之后不按任何键也完成。
  @Test
  void releaseRTWithCoralDetectedStillTransfers() {
    keys(Key.RT);
    tick();
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    // 检测到 Coral 时 intake 还没有放稳，此时松开 RT，不回等待状态。
    intakeIO.linebreak = false;
    keys();
    tick();
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    // intake 放稳后确认有料，进入 PRE_HANDOFF。
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.CORAL_PRE_HANDOFF, 10);
    assertEquals(SystemState.CORAL_PRE_HANDOFF, superstructure.state());
    assertEquals(HeldPiece.CORAL_INTAKE, superstructure.heldPiece());
    // 不按任何键：PRE_HANDOFF 到位后进入 HANDOFF。
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 20);
    assertEquals(SystemState.CORAL_HANDOFF, superstructure.state());
    // 手臂有料 → CORAL_ARM → IDLE；没有动作键按住，完成标记随即清除。
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertFalse(superstructure.isActionCompleted());
  }

  // 转运途中取消：Coral 留在 intake 上回到等待状态；按 LT 续转运，中途松开 LT 转运照常完成。
  @Test
  void cancelDuringTransferKeepsCoralInIntakeAndLtContinuesTransfer() {
    keys(Key.RT);
    intakeIO.linebreak = false;
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.CORAL_PRE_HANDOFF, 10);
    assertEquals(HeldPiece.CORAL_INTAKE, superstructure.heldPiece());
    // B 取消：安全回收后回等待状态，归属保留在 intake。
    keys(Key.B);
    tick();
    assertEquals(SystemState.CANCEL, superstructure.state());
    keys();
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 30);
    assertEquals(HeldPiece.CORAL_INTAKE, superstructure.heldPiece());
    // 取消回到等待状态会置动作完成标记：全松一个周期清除后，LT 续转运 → PRE_TRANSFER。
    tick();
    assertFalse(superstructure.isActionCompleted());
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_PRE_TRANSFER, superstructure.state());
    // 松开 LT：仍进入 HANDOFF 并完成。
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 20);
    keys();
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
  }

  @Test
  void coralL1ReverseHandoffFromCoralArm() {
    reachCoralArmAndClearCompleted();
    // 选 L1 + LT → REVERSE_HANDOFF。
    keys(Key.LT, Key.RIGHT);
    tick(2);
    assertEquals(SystemState.CORAL_REVERSE_HANDOFF, superstructure.state());
    // intake 有料 → CORAL_INTAKE + PRE_TROUGH。
    intakeIO.linebreak = false;
    runUntil(() -> superstructure.state() == SystemState.CORAL_PRE_TROUGH, 20);
    assertEquals(HeldPiece.CORAL_INTAKE, superstructure.heldPiece());
  }

  @Test
  void l1PreTroughPlusRbEntersTrough() {
    reachCoralArmAndClearCompleted();
    keys(Key.LT, Key.RIGHT);
    tick(2);
    assertEquals(SystemState.CORAL_REVERSE_HANDOFF, superstructure.state());
    intakeIO.linebreak = false;
    runUntil(() -> superstructure.state() == SystemState.CORAL_PRE_TROUGH, 20);
    // PRE_TROUGH 到位 + RB → TROUGH。
    snapToStageTarget();
    keys(Key.LT, Key.RB);
    runUntil(() -> superstructure.state() == SystemState.CORAL_TROUGH, 30);
    assertEquals(SystemState.CORAL_TROUGH, superstructure.state());
    // 松 RB → IDLE，停止送料，归属保留。
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertFalse(arm.lastRoller().isFeeding(), "Arm roller should not feed after RB release");
    assertEquals(HeldPiece.CORAL_INTAKE, superstructure.heldPiece());
  }

  @Test
  void troughClearsCoralThenIdles() {
    reachCoralArmAndClearCompleted();
    keys(Key.LT, Key.RIGHT);
    tick(2);
    intakeIO.linebreak = false;
    runUntil(() -> superstructure.state() == SystemState.CORAL_PRE_TROUGH, 20);
    snapToStageTarget();
    keys(Key.LT, Key.RB);
    runUntil(() -> superstructure.state() == SystemState.CORAL_TROUGH, 30);
    // 槽位吐料后 intake 显示无料 → 清除归属，回 IDLE。
    intakeIO.linebreak = true;
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 30);
    assertEquals(HeldPiece.NONE, superstructure.heldPiece());
  }

  // 没有取到料时松开动作键，取料和准备阶段都回到 Idle：RT、A、Y、LT 四条入口各核对一次。
  @Test
  void releasingActionKeyReturnsToIdleFromIntakeAndPrepare() {
    keys(Key.RT);
    tick();
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    keys();
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());

    keys(Key.A);
    tick();
    assertEquals(SystemState.CORAL_ARM_SOURCE, superstructure.state());
    keys();
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());

    keys(Key.Y);
    tick();
    assertEquals(SystemState.CORAL_SOURCE_INTAKE, superstructure.state());
    keys();
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());

    reachCoralArmAndClearCompleted();
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    keys();
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
  }

  // 得分链启动后松开 RB：START_SCORE 与 PLACE_SCORE 都回到 Idle，归属保留。
  @Test
  void releasingRbReturnsToIdleFromScoringChain() {
    reachCoralArmAndClearCompleted();
    keys(Key.LT);
    tick();
    snapToStageTarget();
    keys(Key.LT, Key.RB);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());

    keys();
    tick();
    reachAfterScore();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
  }

  // ===== Coral：源站取料、臂源站取料 =====

  // 源站取料检测到 Coral 时松开 Y：转运自动完成。
  @Test
  void releaseYWithCoralDetectedStillTransfers() {
    keys(Key.Y);
    tick();
    assertEquals(SystemState.CORAL_SOURCE_INTAKE, superstructure.state());
    // linebreak=false（有料）→ 确认 CORAL_INTAKE，进入 PRE_TRANSFER。
    intakeIO.linebreak = false;
    keys();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PRE_TRANSFER, 20);
    assertEquals(HeldPiece.CORAL_INTAKE, superstructure.heldPiece());
    // 不按任何键：PRE_TRANSFER 到位后进入 HANDOFF。
    runUntil(() -> superstructure.state() == SystemState.CORAL_HANDOFF, 20);
    assertEquals(SystemState.CORAL_HANDOFF, superstructure.state());
    // arm 25A → CORAL_ARM → IDLE。
    intakeIO.linebreak = true;
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
  }

  @Test
  void coralArmSourceTakesCoralThenWaitsForKeysReleased() {
    keys(Key.A);
    tick();
    assertEquals(SystemState.CORAL_ARM_SOURCE, superstructure.state());
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    // A 仍按住：动作完成标记阻塞新请求，不会再次取料。
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertTrue(superstructure.isActionCompleted());
    keys();
    tick();
    assertFalse(superstructure.isActionCompleted());
  }

  // ===== Coral：L2–L4 得分链 =====

  @Test
  void afterScoreReleaseRbStopsFeedingAndRecovers() {
    reachCoralArmAndClearCompleted();
    reachAfterScore();
    assertEquals(SystemState.CORAL_AFTER_SCORE, superstructure.state());
    // 松 RB：当周期停止送料并回收，归属保留。
    snapToStageTarget();
    keys();
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertFalse(arm.lastRoller().isFeeding(), "Arm roller should not feed after RB release");
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
  }

  @Test
  void afterScoreRollerStartsBeforeReady() {
    reachCoralArmAndClearCompleted();
    reachAfterScore();
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    // 机构仍在 PLACE 位置：未到位，但持料的 AFTER 立即出料。
    assertFalse(superstructure.ready(), "Should not be ready before snapping to AFTER target");
    assertEquals(
        Arm.RollerState.SLOW_OUT,
        arm.lastRoller(),
        "AFTER roller should be SLOW_OUT immediately, before ready");
    // 低电流 → 清除归属；之后滚筒 OFF，仍留在 AFTER 等回收到位。
    armIO.rollerStatorCurrentAmps = 0.0;
    tick(20);
    assertEquals(HeldPiece.NONE, superstructure.heldPiece(), "Held piece should clear");
    assertEquals(
        SystemState.CORAL_AFTER_SCORE, superstructure.state(), "Should stay AFTER until ready");
    assertFalse(arm.lastRoller().isFeeding(), "Roller should stop after clearing");
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 30);
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
  }

  @Test
  void afterScoreClearsOnLowCurrentAndHasObjectFalse() {
    reachCoralArmAndClearCompleted();
    reachAfterScore();
    snapToStageTarget();
    // AFTER 持料时立即出料，电流 0A → 手臂无料 → 清空；等回收到位后结束。
    armIO.rollerStatorCurrentAmps = 0.0;
    tick(20);
    assertEquals(HeldPiece.NONE, superstructure.heldPiece());
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
  }

  @Test
  void off0ThenAfter25ADoesNotClearEarlyAndTimesOut() {
    reachCoralArmAndClearCompleted();
    reachAfterScore();
    // AFTER 持料时立即出料，但电流保持 25A（卡料），不清空。
    snapToStageTarget();
    armIO.rollerStatorCurrentAmps = 25.0;
    tick(10);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    // 持续送料 2s → 物料超时，当周期全部输出为零。
    elapse(2.1);
    tick();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(superstructure.faultLatched());
    assertEquals(Superstructure.FaultReason.MATERIAL_TIMEOUT, superstructure.faultReason());
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    assertEquals(0.0, armIO.rollerAppliedVolts, 1e-9);
    assertEquals(0.0, intakeIO.rollerVolts, 1e-9);
    assertEquals(0.0, intakeIO.centeringVolts, 1e-9);
    assertTrue(elevatorIO.stopped);
  }

  @Test
  void midRangeCurrentPreventsClearing() {
    reachCoralArmAndClearCompleted();
    reachAfterScore();
    snapToStageTarget();
    // 5..25A 之间的电流不满足清空判据（需低于 5A），归属保持。
    armIO.rollerStatorCurrentAmps = 10.0;
    tick(20);
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    assertEquals(SystemState.CORAL_AFTER_SCORE, superstructure.state());
  }

  @Test
  void l2PlaceClearThenWaitDistanceNoFalseTimeout() {
    reachCoralArmAndClearCompleted();
    // 近 reef 位姿：放置距离门未达，PLACE 等待。
    testPose = nearReefPose(1.4);
    keys(Key.LT, Key.DOWN);
    tick();
    assertEquals(CoralLevel.L2, superstructure.coralLevel());
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    snapToStageTarget();
    keys(Key.LT, Key.RB);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    snapToStageTarget();
    assertEquals(SystemState.CORAL_PLACE_SCORE, superstructure.state());
    // PLACE 到位后出料，低电流 + 手臂无料 → 清除归属。
    armIO.rollerStatorCurrentAmps = 0.0;
    tick(20);
    assertEquals(HeldPiece.NONE, superstructure.heldPiece());
    assertFalse(superstructure.faultLatched(), "Should not fault after material cleared");
    // 放置距离门未达：机构已到位，等待期间不超时。
    snapToStageTarget();
    elapse(3.5);
    tick();
    assertFalse(superstructure.faultLatched(), "Should not fault during placement distance wait");
    assertEquals(SystemState.CORAL_PLACE_SCORE, superstructure.state());
    // 远离 reef → 放置距离门达成 → AFTER。
    testPose = new Pose2d(0.5, 0.5, Rotation2d.ZERO);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_AFTER_SCORE, 30);
    assertEquals(SystemState.CORAL_AFTER_SCORE, superstructure.state());
  }

  @Test
  void l3PlaceClearsThenAfterCompletesWithoutReClear() {
    reachCoralArmAndClearCompleted();
    testPose = nearReefPose(1.4);
    keys(Key.LT, Key.LEFT);
    tick();
    assertEquals(CoralLevel.L3, superstructure.coralLevel());
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    snapToStageTarget();
    keys(Key.LT, Key.RB);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    snapToStageTarget();
    assertEquals(SystemState.CORAL_PLACE_SCORE, superstructure.state());
    // PLACE 到位出料，低电流 → 清除归属；已清空后滚筒 OFF，仍等距离门。
    armIO.rollerStatorCurrentAmps = 0.0;
    runUntil(() -> superstructure.heldPiece() == HeldPiece.NONE, 30);
    assertFalse(arm.lastRoller().isFeeding(), "Roller should stop after clearing");
    assertEquals(SystemState.CORAL_PLACE_SCORE, superstructure.state());
    assertFalse(superstructure.faultLatched(), "Should not fault after clearing in PLACE");
    testPose = new Pose2d(0.5, 0.5, Rotation2d.ZERO);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_AFTER_SCORE, 30);
    assertEquals(SystemState.CORAL_AFTER_SCORE, superstructure.state());
    // 已在 PLACE 清空：AFTER 等回收到位后结束，不重复要求清空样本。
    assertEquals(HeldPiece.NONE, superstructure.heldPiece());
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 30);
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    // 旧按键仍按住（LT+RB），动作完成标记阻塞新的取料。
    assertTrue(superstructure.isActionCompleted());
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
  }

  @Test
  void l3PlaceRollerOffBeforeReadyThenSlowOut() {
    reachCoralArmAndClearCompleted();
    testPose = nearReefPose(1.4);
    keys(Key.LT, Key.LEFT);
    tick();
    assertEquals(CoralLevel.L3, superstructure.coralLevel());
    snapToStageTarget();
    keys(Key.LT, Key.RB);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    assertEquals(SystemState.CORAL_PLACE_SCORE, superstructure.state());
    // PLACE 未到位：滚筒 OFF，不清料。
    assertFalse(superstructure.ready(), "Should not be ready before snapping");
    assertEquals(Arm.RollerState.OFF, arm.lastRoller(), "PLACE roller should be OFF before ready");
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    // 到位后出料；L3 有距离门，留在 PLACE。
    snapToStageTarget();
    runUntil(() -> superstructure.ready(), 30);
    assertEquals(
        Arm.RollerState.SLOW_OUT, arm.lastRoller(), "PLACE roller should be SLOW_OUT after ready");
    assertEquals(
        SystemState.CORAL_PLACE_SCORE,
        superstructure.state(),
        "L3 with distance gate should stay in PLACE");
  }

  // ===== Algae =====

  @Test
  void algaeYReefGetToRestCompletePath() {
    switchToAlgae();
    // Y 按住 → PRE_GET；方向键上选取料高度。
    keys(Key.Y, Key.UP);
    tick();
    assertEquals(AlgaePickupHeight.HIGH, superstructure.algaePickupHeight());
    assertEquals(SystemState.ALGAE_PRE_GET, superstructure.state());
    runUntil(() -> superstructure.state() == SystemState.ALGAE_GET, 20);
    assertEquals(SystemState.ALGAE_GET, superstructure.state());
    // 手臂有料 → POST_GET → REST。
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.ALGAE_ARM, superstructure.heldPiece());
    runUntil(() -> superstructure.state() == SystemState.ALGAE_REST, 30);
    assertEquals(SystemState.ALGAE_REST, superstructure.state());
  }

  @Test
  void algaeGetYReleasedAfterTakingAlgaeKeepsHeldPiece() {
    switchToAlgae();
    keys(Key.Y);
    tick();
    runUntil(() -> superstructure.state() == SystemState.ALGAE_GET, 20);
    // 手臂有料后松开 Y：不回 Idle，等观测有效后带着料去 POST_GET，再到 REST。
    settleDebouncer(25.0, 20);
    keys();
    runUntil(() -> superstructure.state() == SystemState.ALGAE_REST, 30);
    assertEquals(HeldPiece.ALGAE_ARM, superstructure.heldPiece());
  }

  @Test
  void algaeGroundIntakeThenBargeScore() {
    switchToAlgae();
    keys(Key.RT);
    tick();
    assertEquals(SystemState.ALGAE_PRE_GROUND, superstructure.state());
    // intake 放下且稳定 → GROUND；手臂有料 → EXIT_GROUND → REST。
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    runUntil(() -> superstructure.state() == SystemState.ALGAE_GROUND, 20);
    settleDebouncer(25.0, 20);
    assertEquals(HeldPiece.ALGAE_ARM, superstructure.heldPiece());
    runUntil(() -> superstructure.state() == SystemState.ALGAE_REST, 30);
    // 全松一个周期清除动作完成标记，再按 LT 准备；到位后按 RB 得分。
    keys();
    tick();
    snapToStageTarget();
    keys(Key.LT);
    tick();
    assertEquals(SystemState.ALGAE_PRE_BARGE, superstructure.state());
    keys(Key.LT, Key.RB);
    runUntil(() -> superstructure.state() == SystemState.ALGAE_SCORE_BARGE, 30);
    assertEquals(SystemState.ALGAE_SCORE_BARGE, superstructure.state());
    // 出料后手臂无料 → 清除归属 → 回 Idle。
    armIO.rollerStatorCurrentAmps = 0.0;
    tick(20);
    assertEquals(HeldPiece.NONE, superstructure.heldPiece());
    assertEquals(SystemState.ALGAE_IDLE, superstructure.state());
  }

  @Test
  void algaeProcessorScoreAndDescore() {
    switchToAlgae();
    // 方向键左选 Processor。
    keys(Key.LEFT);
    tick();
    assertEquals(AlgaeScoreTarget.PROCESSOR, superstructure.algaeScoreTarget());
    // A 按住清障，松开回 Idle。
    keys(Key.A);
    tick();
    assertEquals(SystemState.ALGAE_DESCORE, superstructure.state());
    keys();
    tick();
    assertEquals(SystemState.ALGAE_IDLE, superstructure.state());
    // 取得 Algae 后 LT 准备 → Processor 得分。
    keys(Key.Y);
    tick();
    runUntil(() -> superstructure.state() == SystemState.ALGAE_GET, 20);
    settleDebouncer(25.0, 20);
    runUntil(() -> superstructure.state() == SystemState.ALGAE_REST, 30);
    keys();
    tick();
    snapToStageTarget();
    keys(Key.LT);
    tick();
    assertEquals(SystemState.ALGAE_PRE_PROCESSOR, superstructure.state());
    keys(Key.LT, Key.RB);
    runUntil(() -> superstructure.state() == SystemState.ALGAE_SCORE_PROCESSOR, 30);
    assertEquals(SystemState.ALGAE_SCORE_PROCESSOR, superstructure.state());
  }

  // ===== 请求键：X 切模式、方向键改选 =====

  @Test
  void xToggleModeFromIdlePreservesHeldPiece() {
    reachCoralArmAndClearCompleted();
    keys(Key.X);
    tick();
    assertEquals(Mode.ALGAE, superstructure.mode());
    // 持 CORAL_ARM：Idle 按归属选择，模式切换不清归属。
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
  }

  @Test
  void modeToggleDuringActionCancelsThenCommits() {
    reachCoralArmAndClearCompleted();
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    // 动作中按 X：先安全回收，回收期间不提交。
    keys(Key.LT, Key.X);
    tick();
    assertEquals(SystemState.CANCEL, superstructure.state());
    assertEquals(Mode.CORAL, superstructure.mode());
    // 回收到 Idle 时提交，归属保留。
    keys();
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 100);
    assertEquals(Mode.ALGAE, superstructure.mode());
    assertEquals(HeldPiece.CORAL_ARM, superstructure.heldPiece());
  }

  @Test
  void dpadLeftSelectsProcessorDpadRightSelectsBarge() {
    switchToAlgae();
    keys(Key.LEFT);
    tick();
    assertEquals(AlgaeScoreTarget.PROCESSOR, superstructure.algaeScoreTarget());
    keys(Key.RIGHT);
    tick();
    assertEquals(AlgaeScoreTarget.BARGE, superstructure.algaeScoreTarget());
  }

  @Test
  void dpadReselectDuringL4PrepareTriggersCancelThenL2() {
    reachCoralArmAndClearCompleted();
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    assertEquals(CoralLevel.L4, superstructure.coralLevel());
    // 持 LT 按下方向键下（L2）：目标不同，先安全回收。
    keys(Key.LT, Key.DOWN);
    tick();
    assertEquals(SystemState.CANCEL, superstructure.state());
    // 旧档位保持到回收完成，L2 尚未提交。
    assertEquals(CoralLevel.L4, superstructure.coralLevel());
    // 回收到 Idle 时提交 L2，并置动作完成标记。
    keys(Key.LT);
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 100);
    assertEquals(CoralLevel.L2, superstructure.coralLevel());
    assertTrue(superstructure.isActionCompleted());
    // LT 仍按住，不重新开始准备。
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    // 松 LT 清除完成标记，再按 LT 用 L2 准备。
    keys();
    tick();
    assertFalse(superstructure.isActionCompleted());
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    assertEquals(CoralLevel.L2, superstructure.coralLevel());
  }

  @Test
  void dpadForCurrentSelectionDoesNotCancel() {
    reachCoralArmAndClearCompleted();
    keys(Key.LT);
    tick();
    assertEquals(CoralLevel.L4, superstructure.coralLevel());
    // 动作中选的仍是 L4：不触发回收。
    keys(Key.LT, Key.UP);
    tick(3);
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
  }

  // ===== 取消与切侧 =====

  @Test
  void bRisingCancelsToIdle() {
    keys(Key.RT);
    tick();
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    keys(Key.RT, Key.B);
    tick();
    assertEquals(SystemState.CANCEL, superstructure.state());
    keys();
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 30);
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
  }

  @Test
  void backRisingStartsSideChange() {
    assertEquals(ArmSide.LEFT, superstructure.side());
    keys(Key.BACK);
    tick();
    assertEquals(SystemState.SIDE_CHANGE, superstructure.state());
    // 子阶段依次推进：当前侧收好 → 抬到竖直 → 新侧收好 → IDLE。
    keys();
    runUntil(() -> superstructure.side() == ArmSide.RIGHT, 100);
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 100);
    assertEquals(ArmSide.RIGHT, superstructure.side());
  }

  @Test
  void manualSideOverrideConsumedOnScoringStart() {
    reachCoralArmAndClearCompleted();
    keys(Key.BACK);
    tick();
    assertEquals(SystemState.SIDE_CHANGE, superstructure.state());
    keys();
    runUntil(() -> superstructure.side() == ArmSide.RIGHT, 100);
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 100);
    assertEquals(ArmSide.RIGHT, superstructure.side());
    // 切侧完成会置动作完成标记：全松一个周期后清除，再按 LT。
    tick();
    assertFalse(superstructure.isActionCompleted());
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    // 手动覆盖优先于按 reef 自动选侧。
    assertEquals(ArmSide.RIGHT, superstructure.side());
    // 覆盖已被消费：取消回 Idle 后再准备，按 reef 自动选回左侧。
    keys(Key.LT, Key.B);
    tick();
    assertEquals(SystemState.CANCEL, superstructure.state());
    keys();
    runUntil(() -> superstructure.state() == SystemState.CORAL_IDLE, 100);
    tick();
    assertFalse(superstructure.isActionCompleted());
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    assertEquals(ArmSide.LEFT, superstructure.side());
  }

  // ===== 启动待机、故障与恢复 =====

  @Test
  void startupIdleKeepsArmUp() {
    assertTrue(superstructure.startupIdle());
    assertEquals(Math.PI, superstructure.stageTarget().armRad(), 1e-6);
    // 电梯目标接近最低点，远低于 PRE_HANDOFF。
    assertTrue(superstructure.stageTarget().elevatorMeters() < 0.05);
    tick(50);
    assertTrue(superstructure.startupIdle());
    assertEquals(Math.PI, superstructure.stageTarget().armRad(), 1e-6);
  }

  @Test
  void startupIdleClearsOnFirstAction() {
    assertTrue(superstructure.startupIdle());
    keys(Key.RT);
    tick();
    assertFalse(superstructure.startupIdle());
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    // 回 Idle 后手臂收到下方。
    keys();
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertEquals(0.0, superstructure.stageTarget().armRad(), 1e-6);
  }

  @Test
  void idleHoldsWithoutFault() {
    tick(100);
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertFalse(superstructure.faultLatched());
  }

  @Test
  void motionTimeoutEntersFault() {
    reachCoralArmAndClearCompleted();
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    // 不把机构摆到目标：电梯 4s 未到位 → 运动超时。
    elapse(5.0);
    tick();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(superstructure.faultLatched());
    assertEquals(Superstructure.FaultReason.MOTION_TIMEOUT_ELEVATOR, superstructure.faultReason());
  }

  @Test
  void mechanismDisconnectEntersFault() {
    armIO.connected = false;
    tick();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertEquals(Superstructure.FaultReason.MECHANISM_DISCONNECT, superstructure.faultReason());
    assertTrue(armIO.stopped);
  }

  @Test
  void gamepadDisconnectStopsUntilKeysReleasedThenRequested() {
    keys(Key.RT);
    tick();
    buttons.connected = false;
    tick();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertEquals(Superstructure.FaultReason.DISABLED, superstructure.faultReason());
    assertTrue(elevatorIO.stopped);
    // 手柄重新连接时 RT 仍按住：保持停止。
    buttons.connected = true;
    tick(5);
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(elevatorIO.stopped);
    keys();
    tick(2);
    keys(Key.Y);
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertFalse(elevatorIO.stopped);
  }

  @Test
  void faultRearmRequiresAllKeysReleasedThenNewRequest() {
    keys(Key.RT);
    tick();
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    // 持续空载取料 → 物料超时，进入停止状态。
    elapse(5.0);
    tick();
    assertTrue(superstructure.faultLatched());
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    // RT 仍按住：不解除锁存。
    tick();
    assertTrue(superstructure.faultLatched());
    // 松所有键：解除锁存，但仍在停止状态。
    keys();
    tick();
    assertFalse(superstructure.faultLatched());
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    // 新请求：停止状态在请求的周期结束，同一周期回到 Idle。
    keys(Key.RT);
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertFalse(superstructure.faultLatched());
  }

  // 故障恢复进入 Idle 时请求键仍被按住：下一个周期能触发入口转移。
  @Test
  void recoveredIdleAcceptsHeldRequestKeyOnNextCycle() {
    keys(Key.RT);
    tick();
    elapse(5.0);
    tick();
    keys();
    tick();
    keys(Key.RT);
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    tick();
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
  }

  @Test
  void disablingStopsOutputsUntilKeysReleasedAndRequested() {
    keys(Key.RT);
    tick();
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    // 动作中禁用：根图被取消，三机构零输出。
    setMode(RobotMode.TELEOPERATED, false);
    tick();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(elevatorIO.stopped);
    assertTrue(armIO.stopped);
    assertTrue(intakeIO.stopped);
    // 重新使能时 RT 仍按住：保持零输出。
    setMode(RobotMode.TELEOPERATED, true);
    startOpMode();
    tick(10);
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(elevatorIO.stopped);
    // 全部松开后仍保持零输出，等新请求。
    keys();
    tick(2);
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(elevatorIO.stopped);
    keys(Key.Y);
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertFalse(elevatorIO.stopped);
  }

  @Test
  void autonomousKeepsMechanismsStoppedAndIgnoresRequests() {
    Scheduler.getDefault().cancel(rootGraph);
    // 全新的上层流程在自动模式下第一次构图：直接从停止状态开始，动作键不触发任何状态。
    setMode(RobotMode.AUTONOMOUS, true);
    superstructure = buildSuperstructure();
    startOpMode();
    keys(Key.RT);
    tick(10);
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(elevatorIO.stopped);
    assertTrue(armIO.stopped);
    assertTrue(intakeIO.stopped);
  }

  @Test
  void cancellingRootGraphStopsOutputs() {
    Scheduler.getDefault().cancel(rootGraph);
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(elevatorIO.stopped);
    assertTrue(armIO.stopped);
    assertTrue(intakeIO.stopped);
  }

  @Test
  void cancellingRootGraphPreservesReefClampContext() {
    reachCoralArmAndClearCompleted();
    // LT → PREPARE_SCORE：进入 Coral L2–L4 得分链，净空钳制生效。
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    assertTrue(superstructure.reefClampActive());
    // 根图被取消：reef 上下文保留，恢复后按原计划安全回收。
    Scheduler.getDefault().cancel(rootGraph);
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(
        superstructure.reefClampActive(),
        "Cancelling the root graph should preserve reefClampActive for safe recovery");
  }

  @Test
  void startupIdlePreservedAcrossDisableRecovery() {
    assertTrue(superstructure.startupIdle());
    assertEquals(Math.PI, superstructure.stageTarget().armRad(), 1e-6);
    setMode(RobotMode.TELEOPERATED, false);
    tick();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    // 重新使能：键全松解除锁存，新请求恢复 Idle，启动待机保留。
    setMode(RobotMode.TELEOPERATED, true);
    startOpMode();
    tick();
    assertFalse(superstructure.faultLatched());
    keys(Key.RT);
    tick();
    assertEquals(SystemState.CORAL_IDLE, superstructure.state());
    assertTrue(superstructure.startupIdle(), "startupIdle should survive disable/recovery");
    assertEquals(Math.PI, superstructure.stageTarget().armRad(), 1e-6);
  }

  // ===== 状态交接 =====

  // 地面取料 → PRE_HANDOFF → HANDOFF，全程按住 RT；交接前后三机构始终有目标，没有零输出的周期。
  @Test
  void stateHandoffsKeepTargetsContinuous() {
    keys(Key.RT);
    intakeIO.linebreak = false;
    intakeIO.positionRad = Intake.PivotState.DOWN.angleRad();
    intakeIO.velocityRadS = 0;
    for (int i = 0; i < 20; i++) {
      tick();
      assertFalse(elevatorIO.stopped, "Elevator lost its target at cycle " + i);
      assertFalse(armIO.stopped, "Arm lost its target at cycle " + i);
      assertFalse(intakeIO.stopped, "Intake lost its target at cycle " + i);
      snapToStageTarget();
    }
    assertEquals(SystemState.CORAL_HANDOFF, superstructure.state());
  }

  // ===== reef 感知与定位等待 =====

  @Test
  void reefClampNotActiveForL1() {
    reachCoralArmAndClearCompleted();
    keys(Key.LT, Key.RIGHT);
    tick(2);
    assertEquals(SystemState.CORAL_REVERSE_HANDOFF, superstructure.state());
    // L1 不是 reef 感知的得分链。
    assertFalse(superstructure.reefClampActive());
  }

  @Test
  void reefClampNotActiveForAlgae() {
    switchToAlgae();
    keys(Key.Y, Key.UP);
    tick(2);
    assertEquals(SystemState.ALGAE_PRE_GET, superstructure.state());
    assertFalse(superstructure.reefClampActive());
  }

  @Test
  void prepareSideLockHeldThroughStartPlaceAfterPoseChange() {
    reachCoralArmAndClearCompleted();
    // reef 左侧位姿：PREPARE 锁定 LEFT。
    testPose = nearReefPose(2.0);
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    assertEquals(ReefSide.LEFT, superstructure.lockedReefSide());
    // 换到右侧位姿：已锁定，不重选；START、PLACE 仍用 LEFT。
    testPose = nearReefPose(-2.0);
    snapToStageTarget();
    keys(Key.LT, Key.RB);
    runUntil(() -> superstructure.state() == SystemState.CORAL_START_SCORE, 30);
    assertEquals(ReefSide.LEFT, superstructure.lockedReefSide());
    snapToStageTarget();
    runUntil(() -> superstructure.state() == SystemState.CORAL_PLACE_SCORE, 30);
    assertEquals(ReefSide.LEFT, superstructure.lockedReefSide());
  }

  @Test
  void localizationWaitPausesTimerThenFaultsOnResumeWithBrokenArm() {
    reachCoralArmAndClearCompleted();
    // 远位姿 → LT 准备 L4，reef 不钳制手臂。
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    snapToStageTarget();
    tick();
    // 定位失效：三机构冻结。手臂停在错误位置，模拟坏手臂。
    testPrecise = false;
    armIO.positionRad = superstructure.stageTarget().armRad() + 1.0;
    armIO.velocityRadS = 0;
    elapse(5.0);
    tick();
    assertFalse(superstructure.faultLatched(), "Should not fault during localization wait");
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    // 定位恢复：手臂仍在错误位置，计时恢复，3s 后手臂运动超时。
    testPrecise = true;
    elapse(3.1);
    tick();
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertEquals(Superstructure.FaultReason.MOTION_TIMEOUT_ARM, superstructure.faultReason());
  }

  @Test
  void localizationWaitFreezesEffectiveAtEntrySnapshot() {
    reachCoralArmAndClearCompleted();
    keys(Key.LT);
    tick();
    assertEquals(SystemState.CORAL_PREPARE_SCORE, superstructure.state());
    snapToStageTarget();
    tick(2);
    // 入口快照：定位失效那一刻的三轴实测。
    double snapElev = elevatorIO.positionMeters;
    double snapArm = armIO.positionRad;
    double snapIntake = intakeIO.positionRad;
    testPrecise = false;
    tick();
    assertFalse(superstructure.ready(), "ready should be false during localization wait");
    // 实测离开快照：有效目标仍停在入口快照，不追随实测。
    elevatorIO.positionMeters = snapElev + 0.4;
    elevatorIO.velocityMps = 0;
    armIO.positionRad = snapArm + 0.8;
    armIO.velocityRadS = 0;
    intakeIO.positionRad = snapIntake + 0.3;
    intakeIO.velocityRadS = 0;
    tick();
    assertFalse(superstructure.ready());
    assertEquals(Arm.RollerState.OFF, arm.lastRoller());
    assertEquals(snapElev, superstructure.currentEffective().elevatorMeters(), 1e-9);
    assertEquals(snapArm, superstructure.currentEffective().armRad(), 1e-9);
    assertEquals(snapIntake, superstructure.currentEffective().intakeRad(), 1e-9);
    // 恢复定位：已锁定的 reef 侧不变。
    ReefSide oldLock = superstructure.lockedReefSide();
    testPrecise = true;
    tick();
    assertEquals(oldLock, superstructure.lockedReefSide());
  }

  // ===== 实际仿真 IO：实时时序驱动 Phoenix 闭环 =====

  // 用实际仿真 IO 替换测试替身，并恢复实时时钟。这三条路径只用动作键；请求绑定仍指向被替换的流程，不在这里使用。
  private void useSimMechanisms(ElevatorConfig elevatorConfig) {
    Scheduler.getDefault().cancel(rootGraph);
    elevator.close();
    arm.close();
    intake.close();
    simElevatorIO = new ElevatorIOSim(elevatorConfig);
    elevator =
        new Elevator(simElevatorIO, elevatorConfig, Timer::getTimestamp, RobotState::isEnabled);
    simArmIO = new ArmIOSim(ArmConfig.combatA());
    arm = new Arm(simArmIO, ArmConfig.combatA(), Timer::getTimestamp, RobotState::isEnabled);
    intake =
        new Intake(
            new IntakeIOSim(IntakeConfig.combatA()),
            IntakeConfig.combatA(),
            Timer::getTimestamp,
            RobotState::isEnabled);
    superstructure = buildSuperstructure();
    SimHooks.resumeTiming();
    startOpMode();
    realtimeTick();
  }

  // 实时时序下的一个控制周期。
  private void realtimeTick() {
    Timer.delay(Constants.LOOP_PERIOD_SECONDS);
    runCycle();
  }

  // 地面取料在 Phoenix 仿真闭环下能稳定到位：按 spec 容差，电梯 .03m/.05m/s、手臂 .1rad/.1rad/s、
  // intake 7°(.122rad)/.1rad/s，连续稳定 .15s 即结束，且不触发故障。
  @Test
  void simIOCalibratesToPiThenGroundIntakeStableNoFault() {
    useSimMechanisms(ElevatorConfig.combatA());
    // 校准完成前手臂物理不推进；取第一个大于 2.0 的有效读数作为初始角。
    double initialArmRad = Double.NaN;
    for (int i = 0; i < 30; i++) {
      realtimeTick();
      if (Double.isNaN(initialArmRad) && arm.positionRad() > 2.0) {
        initialArmRad = arm.positionRad();
      }
      if (!Double.isNaN(initialArmRad)) {
        break;
      }
    }
    assertEquals(
        Math.PI,
        initialArmRad,
        0.3,
        "Initial arm angle should be ~PI after calibration, got " + initialArmRad);
    // 使能 RT → CORAL_GROUND_INTAKE，稳定 .15s 即结束。
    keys(Key.RT);
    double stableStart = -1;
    double elevatorTarget = 0;
    double armTarget = 0;
    double intakeTarget = 0;
    boolean reachedGroundIntake = false;
    for (int i = 0; i < 400; i++) {
      realtimeTick();
      reachedGroundIntake |= superstructure.state() == SystemState.CORAL_GROUND_INTAKE;
      elevatorTarget = superstructure.stageTarget().elevatorMeters();
      armTarget = superstructure.stageTarget().armRad();
      intakeTarget = superstructure.stageTarget().intakeRad();
      double elevatorError = Math.abs(elevator.positionMeters() - elevatorTarget);
      double armError = Math.abs(arm.positionRad() - armTarget);
      double intakeError = Math.abs(intake.positionRad() - intakeTarget);
      boolean elevatorStable = elevatorError < 0.03 && Math.abs(elevator.velocityMps()) < 0.05;
      boolean armStable = armError < 0.1 && Math.abs(arm.velocityRadS()) < 0.1;
      boolean intakeStable = intakeError < 0.122 && Math.abs(intake.velocityRadS()) < 0.1;
      boolean stable = elevatorStable && armStable && intakeStable;
      if (stable && stableStart < 0) {
        stableStart = Timer.getTimestamp();
      } else if (!stable) {
        stableStart = -1;
      }
      // 连续稳定 .15s 即结束，早于 2s 的物料超时。
      if (stableStart > 0 && Timer.getTimestamp() - stableStart >= 0.15 - 1e-9) {
        break;
      }
    }
    assertTrue(reachedGroundIntake, "Should reach CORAL_GROUND_INTAKE");
    assertEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    assertEquals(elevatorTarget, elevator.positionMeters(), 0.03, "Elevator position error");
    assertTrue(Math.abs(elevator.velocityMps()) < 0.05, "Elevator velocity stable");
    assertEquals(armTarget, arm.positionRad(), 0.1, "Arm position error");
    assertTrue(Math.abs(arm.velocityRadS()) < 0.1, "Arm velocity stable");
    assertEquals(intakeTarget, intake.positionRad(), 0.122, "Intake position error");
    assertTrue(Math.abs(intake.velocityRadS()) < 0.1, "Intake velocity stable");
    assertTrue(stableStart > 0, "Mechanisms never reached stable state");
    assertFalse(superstructure.faultLatched(), "Ground intake stable should not fault");
  }

  // 持续空载 RT（无料）必然物料超时：进入停止状态，不在 GROUND_INTAKE，输出为零。
  @Test
  void simIOGroundIntakeNoLoadTimesOutAsMaterialTimeout() {
    useSimMechanisms(ElevatorConfig.combatA());
    keys(Key.RT);
    for (int i = 0; i < 1100; i++) {
      realtimeTick();
      if (superstructure.faultLatched()) {
        break;
      }
    }
    assertEquals(SystemState.FAULT_LATCHED, superstructure.state());
    assertTrue(superstructure.faultLatched());
    assertEquals(Superstructure.FaultReason.MATERIAL_TIMEOUT, superstructure.faultReason());
    assertNotEquals(SystemState.CORAL_GROUND_INTAKE, superstructure.state());
    // 再推进两个周期，让停止电压在 SimState 发布后读取。
    realtimeTick();
    realtimeTick();
    var elevatorInputs = new ElevatorIO.ElevatorIOInputs();
    simElevatorIO.updateInputs(elevatorInputs);
    assertEquals(0.0, elevatorInputs.appliedVolts, 0.5, "Elevator output near zero after fault");
    var armInputs = new ArmIO.ArmIOInputs();
    simArmIO.updateInputs(armInputs);
    assertEquals(0.0, armInputs.appliedVolts, 0.5, "Arm pivot output near zero after fault");
    assertEquals(0.0, armInputs.rollerAppliedVolts, 0.5, "Arm roller output near zero after fault");
    assertEquals(
        Intake.RollerState.OFF, intake.requestedRoller(), "Intake roller stopped after fault");
  }

  // 反例：负 kP（方向错误）让电梯到不了目标，证明测试经过 Phoenix 控制链，没有绕开它。
  @Test
  void simIOWrongKpMovesElevatorWrongDirection() {
    // 在正确配置的基础上只把 kP 改成负值。
    ElevatorConfig correct = ElevatorConfig.combatA();
    var wrongConfig =
        new ElevatorConfig(
            correct.leaderMotorId(),
            correct.followerMotorId(),
            correct.kGVolts(),
            -70.0,
            correct.mmCruiseMps(),
            correct.mmAccelMps2(),
            correct.statorCurrentLimitAmps(),
            correct.supplyCurrentLimitAmps(),
            correct.lowerSetpointMeters(),
            correct.upperSetpointMeters(),
            correct.toleranceMeters(),
            correct.settleVelocityMps(),
            correct.settleSeconds(),
            correct.timeoutSeconds(),
            correct.atTargetToleranceMeters(),
            correct.atTargetSettleSeconds(),
            correct.motorModel(),
            correct.motorCount(),
            correct.carriageMassKg(),
            correct.spoolRadiusMeters(),
            correct.gearing(),
            correct.minMeters(),
            correct.maxMeters(),
            correct.gravity());
    useSimMechanisms(wrongConfig);
    keys(Key.RT);
    realtimeTick();
    double target = superstructure.stageTarget().elevatorMeters();
    assertTrue(
        target > 0.1, "Ground intake elevator target should be significantly > 0, got " + target);
    for (int i = 0; i < 150; i++) {
      realtimeTick();
    }
    assertTrue(
        Math.abs(elevator.positionMeters() - target) > 0.03,
        "Wrong kP should prevent reaching the target, position=" + elevator.positionMeters());
  }
}
