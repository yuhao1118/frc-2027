// 手臂唯一资源持有者：pivot 位置闭环 + roller duty 控制 + hasObject 双 debouncer 料件检测。
// 上层流程每周期调用 applyGoal 写入请求姿态、约束后的 pivot 目标和滚筒状态，并查询到位、运动超时和物料状态；
// 位置闭环交给 Phoenix IO（MotionMagicVoltage + native Arm_Cosine），Java 里没有位置环计算。
package frc.robot.subsystems.arm;

import frc.robot.subsystems.MotionTimer;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;

/** 手臂机构：pivot 位置目标输出 + roller duty 控制 + 双 debouncer hasObject。 */
public final class Arm implements Mechanism, AutoCloseable {
  /** arm pivot 目标姿态，rawAngleRad 为 RIGHT 侧正约定，mirrored=true 时 LEFT 侧取负镜像。 */
  public enum PivotState {
    UP(Math.PI, false),
    ALGAE_UP(Math.PI, false),
    DOWN(0.0, false),
    SCORE_CORAL(Math.toRadians(130.0), true),
    FINISH_SCORE_CORAL(Math.toRadians(105.0), true),
    ABOVE_SCORE_CORAL(Math.toRadians(160.0), true),
    L4_SCORE_CORAL(Math.toRadians(135.0), true),
    L4_FINISH_SCORE_CORAL(Math.toRadians(100.0), true),
    GET_ALGAE(Math.toRadians(100.0), true),
    POST_ALGAE(Math.toRadians(110.0), true),
    DESCORE_ALGAE(Math.toRadians(110.0), true),
    SAFE_INSIDE_ROBOT_ANGLE(Math.toRadians(140.0), true),
    PRE_BARGE(Math.toRadians(160.0), true),
    BARGE_SCORE(Math.toRadians(160.0), true),
    PROCESSOR(Math.toRadians(70.0), true),
    ALGAE_GROUND_PICKUP(Math.toRadians(-78.0), false),
    EXIT_ALGAE_GROUND_PICKUP(Math.toRadians(-95.0), false);

    private final double rawAngleRad;
    private final boolean mirrored;

    PivotState(double rawAngleRad, boolean mirrored) {
      this.rawAngleRad = rawAngleRad;
      this.mirrored = mirrored;
    }

    public double rawAngleRad() {
      return rawAngleRad;
    }

    public boolean mirrored() {
      return mirrored;
    }

    /** 按 side 返回目标角度（RIGHT=正原值，LEFT=负镜像）。固定角度（如地面 -78°）不镜像。 */
    public double angleFor(Side side) {
      if (mirrored && side == Side.LEFT) {
        return -rawAngleRad;
      }
      return rawAngleRad;
    }
  }

  /** roller duty cycle（×12V ref=电压）。 */
  public enum RollerState {
    OFF(0.0),
    SLOW_IDLE(-0.035),
    FAST_IDLE(-0.1),
    IDLE(-0.035),
    ALGAE_IDLE(-0.225),
    IN(-1.0),
    SLOW_OUT(0.075),
    OUT(1.0),
    DESCORE(0.8);

    private final double dutyCycle;

    RollerState(double dutyCycle) {
      this.dutyCycle = dutyCycle;
    }

    public double dutyCycle() {
      return dutyCycle;
    }

    public double volts(double ref) {
      return dutyCycle * ref;
    }

    /** Idle/SlowIdle 用低阈值，其余用高阈值。 */
    public boolean usesIdleThreshold() {
      return this == IDLE || this == SLOW_IDLE;
    }

    /** 是否在吐料（Out/SlowOut），用于清空确认。Descore 是持续清障，不按吐料清空确认。 */
    public boolean isScoring() {
      return this == OUT || this == SLOW_OUT;
    }

    /** 是否在实际送料（In/Out/SlowOut），用于物料超时与 ObservationValid。Descore 是清障动作，不计送料超时。 */
    public boolean isFeeding() {
      return this == IN || this == OUT || this == SLOW_OUT;
    }
  }

  /** arm 侧别。 */
  public enum Side {
    LEFT,
    RIGHT
  }

  private final ArmIO io;
  private final ArmConfig config;
  private final DoubleSupplier clock;
  private final BooleanSupplier enabled;
  private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();
  private final MotionTimer motion;

  // requestedPivot 是上层流程请求的姿态；effectivePivotRad 是约束后实际下发的目标。
  private PivotState requestedPivot = PivotState.UP;
  private double effectivePivotRad = Math.PI;
  private RollerState requestedRoller = RollerState.OFF;
  private RollerState lastRoller = RollerState.OFF;
  private boolean stopPending = true;

  // 实际下发的控制模式与请求（机构类维护并 recordOutput，不放 Inputs；REPLAY 重算）。
  private String pivotControlMode = "Stop";
  private double pivotPositionRequestRad = Double.NaN;
  private String rollerControlMode = "Stop";
  private double rollerDutyRequest = Double.NaN;

  // 双 debouncer：coral 0.15s / algae 0.25s，kBoth 上升下降都去抖。
  private final TimedDebouncer coralDebounce;
  private final TimedDebouncer algaeDebounce;
  private boolean hasObjectLatched;

  // 物料计时（秒）：送料计时用于送料超时；清空计时用于确认物料离开。
  private double feedSinceSec = Double.NaN;
  private double clearSinceSec = Double.NaN;

  public Arm(ArmIO io, ArmConfig config, DoubleSupplier clock, BooleanSupplier enabled) {
    this.io = io;
    this.config = config;
    this.clock = clock;
    this.enabled = enabled;
    this.motion = new MotionTimer(clock, config.settleSeconds());
    this.coralDebounce = new TimedDebouncer(clock, config.coralDebounceSeconds(), false);
    this.algaeDebounce = new TimedDebouncer(clock, config.algaeDebounceSeconds(), false);
  }

  /** 禁用信号：零输出 + 重置 stopPending + actual roller 归 Off（避免 debouncer 用旧 roller 模式）。 */
  public void handleDisabled() {
    stopPending = true;
    requestedRoller = RollerState.OFF;
    lastRoller = RollerState.OFF;
    feedSinceSec = Double.NaN;
    clearSinceSec = Double.NaN;
    setZeroOutput();
    recordOutputs();
  }

  public void readInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Arm/Inputs", inputs);
    if (stopPending && enabled.getAsBoolean()) {
      effectivePivotRad = inputs.positionRad;
      stopPending = false;
    }
    // 双 debouncer 持续计算，按上一周期 roller 模式选阈值。
    double threshold;
    if (lastRoller.usesIdleThreshold()) {
      threshold = config.idleCurrentThresholdAmps();
    } else {
      threshold = config.activeCurrentThresholdAmps();
    }
    boolean undebounced = inputs.rollerStatorCurrentAmps > threshold;
    boolean debouncedCoral = coralDebounce.calculate(undebounced);
    boolean debouncedAlgae = algaeDebounce.calculate(undebounced);
    if (lastRoller == RollerState.ALGAE_IDLE) {
      hasObjectLatched = debouncedAlgae;
    } else {
      hasObjectLatched = debouncedCoral;
    }
    if (!enabled.getAsBoolean()) {
      recordOutputs();
    }
  }

  /**
   * 写入本周期的目标：pivot 位置目标交给 Phoenix IO（MotionMagicVoltage+FF），roller 用 DutyCycleOut。
   *
   * @param pivot 上层流程请求的姿态，只用于日志
   * @param pivotRad 约束后实际下发的 pivot 目标（弧度）
   * @param roller 滚筒状态
   */
  public void applyGoal(PivotState pivot, double pivotRad, RollerState roller) {
    requestedPivot = pivot;
    effectivePivotRad = Math.clamp(pivotRad, config.minRad(), config.maxRad());
    requestedRoller = roller;
    if (!enabled.getAsBoolean() || !inputs.connected) {
      // 断连/禁用：零输出同时 actual roller 归 Off，避免 debouncer 用旧模式。
      requestedRoller = RollerState.OFF;
      lastRoller = RollerState.OFF;
      setZeroOutput();
      recordOutputs();
      return;
    }
    io.setPivotPositionRad(effectivePivotRad);
    double rollerDuty = roller.dutyCycle();
    io.setRollerDutyCycle(rollerDuty);
    // 维护实际下发的控制模式与请求（recordOutput 用，非设备读回）。
    pivotControlMode = "MotionMagicVoltage";
    pivotPositionRequestRad = effectivePivotRad;
    rollerControlMode = "DutyCycle";
    rollerDutyRequest = rollerDuty;
    lastRoller = roller;
    recordOutputs();
  }

  // ===== 上层流程的查询：到位与运动超时 =====

  /** 进入新的一步时调用一次：运动计时清零，送料和清空计时也清零。 */
  public void startMotion() {
    motion.restart();
    feedSinceSec = Double.NaN;
    clearSinceSec = Double.NaN;
  }

  /** 是否停在指定角度：位置在容差内、速度低于稳定阈值，并保持一段时间。 */
  public boolean atTarget(double rad) {
    return motion.settled(withinTarget(rad));
  }

  /** 每周期调用一次：被限制住时不累计可运动时间。 */
  public void tickMotion(boolean held) {
    motion.tick(held);
  }

  /** 运动超时：没有停在指定角度，并且可运动时间超过时限。 */
  public boolean motionTimedOut(double rad) {
    return !withinTarget(rad) && motion.expired(config.timeoutSeconds());
  }

  private boolean withinTarget(double rad) {
    return Math.abs(inputs.positionRad - rad) < config.toleranceRad()
        && Math.abs(inputs.velocityRadS) < config.stableVelocityRadS();
  }

  // ===== 上层流程的查询：物料 =====

  /** 每周期调用一次，推进送料计时和清空计时。送料计时从上一周期滚筒在送料时开始，清障不计。 */
  public void tickMaterial() {
    double now = clock.getAsDouble();
    if (lastRoller.isFeeding()) {
      if (Double.isNaN(feedSinceSec)) {
        feedSinceSec = now;
      }
    } else {
      feedSinceSec = Double.NaN;
    }
    updateClearSince(now);
    // 物料清空确认后结束送料计时，防止跨阶段或等待净空时误超时。
    if (pieceCleared()) {
      feedSinceSec = Double.NaN;
    }
  }

  /** 结束送料计时：确认物料归属、或等待期间不送料时调用。 */
  public void resetFeedTimer() {
    feedSinceSec = Double.NaN;
  }

  /** 已确认持有物料：电流判定有料，并且上一周期滚筒确实在转动。 */
  public boolean hasPiece() {
    return hasObjectLatched && observationValid();
  }

  /** 已确认物料离开：吐料时电流低于阈值并持续一段时间，并且电流判定无料。电流达到卡料阈值时不算离开。 */
  public boolean pieceCleared() {
    if (!observationValid() || Double.isNaN(clearSinceSec)) {
      return false;
    }
    if (inputs.rollerStatorCurrentAmps >= config.jamCurrentThresholdAmps()) {
      return false;
    }
    return clock.getAsDouble() - clearSinceSec >= config.clearingSeconds() && !hasObjectLatched;
  }

  /** 送料超时：持续送料超过时限，物料状态还没有变化。 */
  public boolean feedTimedOut() {
    return !Double.isNaN(feedSinceSec)
        && clock.getAsDouble() - feedSinceSec >= config.feedTimeoutSeconds();
  }

  /** 观测有效：上一周期滚筒确实在送料。物料确认只在观测有效时进行。 */
  public boolean observationValid() {
    return inputs.connected && lastRoller.isFeeding();
  }

  /** 送料计时起点（秒），没有在送料时为 NaN。 */
  public double feedSinceSec() {
    return feedSinceSec;
  }

  /** 清空计时起点（秒），没有在累计时为 NaN。 */
  public double clearSinceSec() {
    return clearSinceSec;
  }

  // 清空计时：吐料且观测有效时，电流低于阈值才累计，否则重置。
  private void updateClearSince(double now) {
    boolean clearing =
        observationValid()
            && lastRoller.isScoring()
            && inputs.rollerStatorCurrentAmps < config.clearingCurrentThresholdAmps();
    if (!clearing) {
      clearSinceSec = Double.NaN;
      return;
    }
    if (Double.isNaN(clearSinceSec)) {
      clearSinceSec = now;
    }
  }

  private void setZeroOutput() {
    io.setPivotStop();
    io.setRollerStop();
    pivotControlMode = "Stop";
    pivotPositionRequestRad = Double.NaN;
    rollerControlMode = "Stop";
    rollerDutyRequest = Double.NaN;
  }

  private void recordOutputs() {
    Logger.recordOutput("Arm/PivotRequested", requestedPivot.name());
    Logger.recordOutput("Arm/PivotEffectiveRad", effectivePivotRad);
    Logger.recordOutput("Arm/RollerRequested", requestedRoller.name());
    Logger.recordOutput("Arm/PositionRad", inputs.positionRad);
    Logger.recordOutput("Arm/VelocityRadS", inputs.velocityRadS);
    // 日志记录设备读回电压（上一周期），仅作诊断输入。
    Logger.recordOutput("Arm/Volts", inputs.appliedVolts);
    Logger.recordOutput("Arm/RollerVolts", inputs.rollerAppliedVolts);
    // 实际下发的控制模式与请求（机构类维护，非设备读回；REPLAY 重算）。
    Logger.recordOutput("Arm/PivotControlMode", pivotControlMode);
    Logger.recordOutput("Arm/PivotPositionRequest", pivotPositionRequestRad);
    Logger.recordOutput("Arm/RollerControlMode", rollerControlMode);
    Logger.recordOutput("Arm/RollerDutyRequest", rollerDutyRequest);
    Logger.recordOutput("Arm/HasObject", hasObjectLatched);
    Logger.recordOutput("Arm/Connected", inputs.connected);
  }

  public double positionRad() {
    return inputs.positionRad;
  }

  public double velocityRadS() {
    return inputs.velocityRadS;
  }

  public double rollerAngleRad() {
    return inputs.rollerAngleRad;
  }

  /** 最近一次下发的滚筒状态；停止输出后为 OFF。 */
  public RollerState lastRoller() {
    return lastRoller;
  }

  /** 电流判定有料（已去抖）；与观测是否有效无关。 */
  public boolean hasObject() {
    return hasObjectLatched;
  }

  public boolean connected() {
    return inputs.connected;
  }

  public double rollerStatorCurrentAmps() {
    return inputs.rollerStatorCurrentAmps;
  }

  @Override
  public void close() {
    setZeroOutput();
    io.close();
  }
}
