// 手臂唯一资源持有者：pivot 状态机 + roller duty 控制 + hasObject 双 debouncer 料件检测。
// Superstructure 写 requestedPivot/Roller，MotionConstrainer 每周期写 effectivePivotRad；
// updateControl 把 effective 目标交给 Phoenix IO（MotionMagicVoltage + native Arm_Cosine）。
package frc.robot.subsystems.arm;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;

/** 手臂子系统：pivot 位置目标输出 + roller duty 控制 + 双 debouncer hasObject。 */
public final class Arm extends SubsystemBase implements AutoCloseable {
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

  // requested 由 Superstructure 写；effective 由 MotionConstrainer 每周期写。
  private PivotState requestedPivot = PivotState.UP;
  private Side requestedSide = Side.LEFT;
  private double effectivePivotRad = Math.PI;
  private RollerState requestedRoller = RollerState.OFF;
  private RollerState lastRoller = RollerState.OFF;
  private boolean stopPending = true;

  // 实际下发的控制模式与请求（Subsystem 维护并 recordOutput，不放 Inputs；REPLAY 重算）。
  private String pivotControlMode = "Stop";
  private double pivotPositionRequestRad = Double.NaN;
  private String rollerControlMode = "Stop";
  private double rollerDutyRequest = Double.NaN;

  // 双 debouncer：coral 0.15s / algae 0.25s，kBoth 上升下降都去抖。
  private final TimedDebouncer coralDebounce;
  private final TimedDebouncer algaeDebounce;
  private boolean hasObjectLatched;

  public Arm(ArmIO io, ArmConfig config, DoubleSupplier clock, BooleanSupplier enabled) {
    this.io = io;
    this.config = config;
    this.clock = clock;
    this.enabled = enabled;
    this.coralDebounce = new TimedDebouncer(clock, config.coralDebounceSeconds(), false);
    this.algaeDebounce = new TimedDebouncer(clock, config.algaeDebounceSeconds(), false);
  }

  /** Superstructure 写 requested pivot + side；effective 由 MotionConstrainer 覆盖。 */
  public void setRequestedPivot(PivotState state, Side side) {
    requestedPivot = state;
    requestedSide = side;
    effectivePivotRad = state.angleFor(side);
  }

  public void setRequestedRoller(RollerState state) {
    requestedRoller = state;
  }

  /** MotionConstrainer 每周期写 clamp 后的 effective pivot rad。 */
  public void setEffectivePivotRad(double rad) {
    effectivePivotRad = Math.clamp(rad, config.minRad(), config.maxRad());
  }

  /** 禁用信号：零输出 + 重置 stopPending + actual roller 归 Off（避免 debouncer 用旧 roller 模式）。 */
  public void handleDisabled() {
    stopPending = true;
    requestedRoller = RollerState.OFF;
    lastRoller = RollerState.OFF;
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

  public void updateControl() {
    if (!enabled.getAsBoolean() || !inputs.connected) {
      // 断连/禁用：零输出同时 actual roller 归 Off，避免 debouncer 用旧模式。
      requestedRoller = RollerState.OFF;
      lastRoller = RollerState.OFF;
      setZeroOutput();
      recordOutputs();
      return;
    }
    // pivot 位置目标交给 Phoenix IO（MotionMagicVoltage+FF），roller 用 DutyCycleOut。
    io.setPivotPositionRad(effectivePivotRad);
    double rollerDuty = requestedRoller.dutyCycle();
    io.setRollerDutyCycle(rollerDuty);
    // 维护实际下发的控制模式与请求（recordOutput 用，非设备读回）。
    pivotControlMode = "MotionMagicVoltage";
    pivotPositionRequestRad = effectivePivotRad;
    rollerControlMode = "DutyCycle";
    rollerDutyRequest = rollerDuty;
    lastRoller = requestedRoller;
    recordOutputs();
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
    // 实际下发的控制模式与请求（Subsystem 维护，非设备读回；REPLAY 重算）。
    Logger.recordOutput("Arm/PivotControlMode", pivotControlMode);
    Logger.recordOutput("Arm/PivotPositionRequest", pivotPositionRequestRad);
    Logger.recordOutput("Arm/RollerControlMode", rollerControlMode);
    Logger.recordOutput("Arm/RollerDutyRequest", rollerDutyRequest);
    Logger.recordOutput("Arm/HasObject", hasObjectLatched);
    Logger.recordOutput("Arm/Connected", inputs.connected);
  }

  public PivotState requestedPivot() {
    return requestedPivot;
  }

  public Side requestedSide() {
    return requestedSide;
  }

  public double effectivePivotRad() {
    return effectivePivotRad;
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

  public RollerState requestedRoller() {
    return requestedRoller;
  }

  public RollerState lastRoller() {
    return lastRoller;
  }

  public boolean hasObject() {
    return hasObjectLatched;
  }

  public boolean connected() {
    return inputs.connected;
  }

  public double rollerStatorCurrentAmps() {
    return inputs.rollerStatorCurrentAmps;
  }

  /** 停止 pivot/roller 输出并标记待重置；requestedRoller/lastRoller 归 Off 避免 debouncer 用旧模式。 */
  public void stop() {
    stopPending = true;
    requestedRoller = RollerState.OFF;
    lastRoller = RollerState.OFF;
    setZeroOutput();
  }

  @Override
  public void close() {
    setZeroOutput();
    io.close();
    CommandScheduler.getInstance().unregisterSubsystem(this);
  }
}
