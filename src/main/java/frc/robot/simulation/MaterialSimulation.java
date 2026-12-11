// SIM 环境物料模型：按当前 SystemState + 上周期实际 roller 输出，延迟模拟物料事件。
// 通过 SimDeviceSim 写入既有 sim:arm:rollerBlocked/blocked 与 sim:intake:linebreak/clear，
// 不改公开 IO 接口与 Assembly 签名。仅 SIM 装配，REAL/REPLAY 不创建。
package frc.robot.simulation;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.intake.Intake;
import frc.robot.superstructure.SuperstructureState.SystemState;
import java.util.Objects;
import java.util.function.BiPredicate;
import java.util.function.DoubleSupplier;
import org.wpilib.hardware.hal.SimBoolean;
import org.wpilib.hardware.hal.SimDevice;
import org.wpilib.hardware.hal.SimDevice.Direction;
import org.wpilib.simulation.SimDeviceSim;

/**
 * SIM 环境物料模型：连续送料后写入物料事件，取消/松键/禁用/送料停止或切手动取消未完成计时。
 *
 * <p>物料事件通过既有 SimDevice 输入句柄写入（{@code sim:arm:rollerBlocked/blocked}、{@code
 * sim:intake:linebreak/clear}）， 机构 IO 照常读取，不改公开接口。GUI 开关 {@code sim:material/automatic} 默认
 * true；关闭后恢复手动物料事件， 保留已有物料状态。动作完成后物料状态保持，不在 Idle 随意清空。
 *
 * <p>Coral 得分清料（PLACE/AFTER）延迟 0.15 秒，其余取料/转运/Algae 仍 0.5 秒。PLACE→AFTER 同属清料事件， 跨阶段不重启计时，避免无谓延迟。
 */
public final class MaterialSimulation implements AutoCloseable {
  private static final double FEED_DELAY_SECONDS = 0.5;
  // Coral 得分清料延迟：与手臂确认物料离开的窗口（Arm.pieceCleared，低电流 0.15 秒）对齐。
  private static final double SCORE_CLEARING_DELAY_SECONDS = 0.15;

  private final DoubleSupplier clock;
  // automatic 开关：默认 true，GUI 可关闭恢复手动物料事件。
  private final SimDevice automaticDevice;
  private final SimBoolean automatic;
  // 既有 SimDevice 的输入句柄（按名称取得，不改 IO 接口）。
  private final SimBoolean armBlocked;
  private final SimBoolean intakeClear;

  // 计时状态：当前正在计时的状态与起点；null 表示无计时。
  private SystemState timingState = null;
  private double feedStartTime;
  private boolean eventDone;

  /** 物料事件规格：送料条件 + 事件目标值（null=不写，保留已有状态）。 */
  private record EventSpec(
      BiPredicate<Arm.RollerState, Intake.RollerState> isFeeding,
      Boolean armBlockedValue,
      Boolean intakeClearValue) {}

  public MaterialSimulation(DoubleSupplier clock) {
    this.clock = clock;
    // 仅 SIM 装配，设备应齐全；缺失直接报具体名，便于定位装配顺序问题。
    automaticDevice =
        Objects.requireNonNull(SimDevice.create("sim:material"), "missing sim:material device");
    automatic =
        Objects.requireNonNull(
            automaticDevice.createBoolean("automatic", Direction.INPUT, true),
            "missing sim:material/automatic");
    // 按名称取得既有 IOSim 创建的 SimDevice 输入句柄，避免改公开 IO 接口和 Assembly 签名。
    armBlocked =
        Objects.requireNonNull(
            new SimDeviceSim("sim:arm:rollerBlocked").getBoolean("blocked"),
            "missing sim:arm:rollerBlocked/blocked");
    intakeClear =
        Objects.requireNonNull(
            new SimDeviceSim("sim:intake:linebreak").getBoolean("clear"),
            "missing sim:intake:linebreak/clear");
  }

  /** 每周期在机构 readInputs 之前推进：用上周期 SystemState + 实际 roller 判断送料， 连续达延迟后写入物料事件。 */
  public void update(
      SystemState state, Arm.RollerState armRoller, Intake.RollerState intakeRoller) {
    // 手动模式：不写事件，取消计时，保留已有物料状态。
    if (!automatic.get()) {
      cancelTimer();
      return;
    }

    EventSpec spec = eventSpecFor(state);
    // 无事件映射或送料停止：取消计时。
    if (spec == null || !spec.isFeeding().test(armRoller, intakeRoller)) {
      cancelTimer();
      return;
    }

    double now = clock.getAsDouble();
    // 状态变化时判断是否需要重新计时。
    if (timingState != state) {
      // 同清料事件（PLACE↔AFTER）不重启计时，避免跨阶段无谓延迟。
      boolean sameCoralClearing =
          timingState != null && isCoralScoreClearing(timingState) && isCoralScoreClearing(state);
      if (!sameCoralClearing) {
        feedStartTime = now;
        eventDone = false;
      }
      timingState = state;
    }

    // 已完成：不再重复写入。
    if (eventDone) {
      return;
    }

    // 连续送料达延迟：写入物料事件。Coral 得分清料 0.15s，其余 0.5s。
    double delay = isCoralScoreClearing(state) ? SCORE_CLEARING_DELAY_SECONDS : FEED_DELAY_SECONDS;
    if (now - feedStartTime >= delay) {
      // EventSpec 的目标值为 null 表示本事件不改该传感器，保留已有状态。
      if (spec.armBlockedValue() != null) {
        armBlocked.set(spec.armBlockedValue());
      }
      if (spec.intakeClearValue() != null) {
        intakeClear.set(spec.intakeClearValue());
      }
      eventDone = true;
    }
  }

  // Coral 得分清料状态：PLACE/AFTER 共用同一清料事件（arm OUT/SLOW_OUT → blocked=false）。
  private static boolean isCoralScoreClearing(SystemState state) {
    return state == SystemState.CORAL_PLACE_SCORE || state == SystemState.CORAL_AFTER_SCORE;
  }

  private void cancelTimer() {
    timingState = null;
    eventDone = false;
  }

  /**
   * 按状态返回物料事件规格；null 表示无自动物料事件（准备态、DESCORE、SIDE_CHANGE、CANCEL、FAULT 等）。
   *
   * <p>事件语义：blocked=true 是滚轮结构被阻挡（Phoenix 自己算电流）；clear=false 是有料挡光、true 是无料通光。
   */
  private static EventSpec eventSpecFor(SystemState state) {
    return switch (state) {
      // Coral 取料：intake IN → 有料挡光（clear=false）。
      case CORAL_GROUND_INTAKE, CORAL_SOURCE_INTAKE ->
          new EventSpec((arm, intake) -> intake == Intake.RollerState.IN, null, false);
      // Coral 转运：arm IN + intake OUT → arm 持料（blocked=true）、intake 无料通光（clear=true）。
      case CORAL_HANDOFF ->
          new EventSpec(
              (arm, intake) -> arm == Arm.RollerState.IN && intake == Intake.RollerState.OUT,
              true,
              true);
      // Coral arm source：arm IN → arm 持料（blocked=true）。
      case CORAL_ARM_SOURCE ->
          new EventSpec((arm, intake) -> arm == Arm.RollerState.IN, true, null);
      // Coral 反转转运：arm OUT + intake IN → arm 无料（blocked=false）、intake 有料（clear=false）。
      case CORAL_REVERSE_HANDOFF ->
          new EventSpec(
              (arm, intake) -> arm == Arm.RollerState.OUT && intake == Intake.RollerState.IN,
              false,
              false);
      // Coral 槽位得分：intake TROUGH_OUT → 无料通光（clear=true）。
      case CORAL_TROUGH ->
          new EventSpec((arm, intake) -> intake == Intake.RollerState.TROUGH_OUT, null, true);
      // Coral 出料解除 arm 持料：PLACE/AFTER 实际 SLOW_OUT/OUT 送料时 arm 无料（blocked=false）。
      // PLACE 未到位滚筒 OFF 不触发；automatic=false 真卡料由手动模式跳过不解除。
      case CORAL_PLACE_SCORE, CORAL_AFTER_SCORE ->
          new EventSpec(
              (arm, intake) -> arm == Arm.RollerState.OUT || arm == Arm.RollerState.SLOW_OUT,
              false,
              null);
      // Algae 取料：arm IN → arm 持料（blocked=true）；PRE_GET 不自动抓料。
      case ALGAE_GET, ALGAE_GROUND ->
          new EventSpec((arm, intake) -> arm == Arm.RollerState.IN, true, null);
      // Algae 得分出料：arm OUT/SLOW_OUT → arm 无料（blocked=false）。
      case ALGAE_SCORE_BARGE, ALGAE_SCORE_PROCESSOR ->
          new EventSpec(
              (arm, intake) -> arm == Arm.RollerState.OUT || arm == Arm.RollerState.SLOW_OUT,
              false,
              null);
      // 其余状态（IDLE/PRE_*/DESCORE/SIDE_CHANGE/CANCEL/FAULT/POST_GET/EXIT_GROUND/REST）无自动物料事件；
      // PLACE 未到位滚筒 OFF 期间不计出料，实际送料时才产生出料事件。
      default -> null;
    };
  }

  @Override
  public void close() {
    automaticDevice.close();
  }
}
