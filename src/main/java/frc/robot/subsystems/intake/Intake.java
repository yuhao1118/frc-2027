// intake 唯一资源持有者：pivot 位置闭环 + roller/centering 电压控制 + linebreak 物料检测。
// 上层流程每周期调用 applyGoal 写入请求姿态、约束后的 pivot 目标和滚筒状态；
// 位置闭环交给 Phoenix IO（MotionMagicVoltage），Java 里没有位置环计算。
package frc.robot.subsystems.intake;

import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;

/** intake 机构：pivot 位置目标输出 + roller/centering 电压控制 + hasCoral=!linebreak + isDownAndStable。 */
public final class Intake implements Mechanism, AutoCloseable {
  /** intake pivot 目标姿态，intakeAngle 向下正（0=Up 收起，126°=Down）。 */
  public enum PivotState {
    UP(0.0),
    DOWN(Math.toRadians(126.0)),
    TROUGH(Math.toRadians(25.639507));

    private final double angleRad;

    PivotState(double angleRad) {
      this.angleRad = angleRad;
    }

    public double angleRad() {
      return angleRad;
    }
  }

  /** intake roller 状态（rollerVolts, centeringVolts）。 */
  public enum RollerState {
    IN(-6.0, -8.0),
    SLOW_IN(-2.0, -3.0),
    TROUGH_OUT(3.25, 0.0),
    OUT(8.0, 0.0),
    OFF(0.0, 0.0),
    ALGAE_MODE_IDLE(0.0, 0.0);

    private final double rollerVolts;
    private final double centeringVolts;

    RollerState(double rollerVolts, double centeringVolts) {
      this.rollerVolts = rollerVolts;
      this.centeringVolts = centeringVolts;
    }

    public double rollerVolts() {
      return rollerVolts;
    }

    public double centeringVolts() {
      return centeringVolts;
    }

    /** 是否在实际送料（In/SlowIn/Out/TroughOut），用于物料超时与 ObservationValid。Off 不计。 */
    public boolean isFeeding() {
      return this == IN || this == SLOW_IN || this == OUT || this == TROUGH_OUT;
    }

    /** 是否在吐料（Out/TroughOut），用于清空确认。 */
    public boolean isScoring() {
      return this == OUT || this == TROUGH_OUT;
    }
  }

  private final IntakeIO io;
  private final IntakeConfig config;
  private final BooleanSupplier enabled;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

  // requestedPivot 是上层流程请求的姿态；effectivePivotRad 是约束后实际下发的目标。
  private PivotState requestedPivot = PivotState.UP;
  private double effectivePivotRad = 0.0;
  private RollerState requestedRoller = RollerState.OFF;
  private boolean stopPending = true;
  // 实际下发的控制模式与请求（Subsystem 维护并 recordOutput，不放 Inputs；REPLAY 重算）。
  private String pivotControlMode = "Stop";
  private double pivotPositionRequestRad = Double.NaN;
  private double rollerVoltsRequest = 0.0;
  private double centeringVoltsRequest = 0.0;

  public Intake(IntakeIO io, IntakeConfig config, BooleanSupplier enabled) {
    this.io = io;
    this.config = config;
    this.enabled = enabled;
  }

  public void handleDisabled() {
    stopPending = true;
    requestedRoller = RollerState.OFF;
    setZeroOutput();
    recordOutputs();
  }

  public void readInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake/Inputs", inputs);
    if (stopPending && enabled.getAsBoolean()) {
      effectivePivotRad = inputs.positionRad;
      stopPending = false;
    }
    if (!enabled.getAsBoolean()) {
      recordOutputs();
    }
  }

  /**
   * 写入本周期的目标：pivot 位置目标交给 Phoenix IO（MotionMagicVoltage），roller/centering 用 VoltageOut。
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
      // 断连/禁用：零输出同时滚筒请求归 Off。
      requestedRoller = RollerState.OFF;
      setZeroOutput();
      recordOutputs();
      return;
    }
    io.setPivotPositionRad(effectivePivotRad);
    double rollerVolts = roller.rollerVolts();
    double centeringVolts = roller.centeringVolts();
    io.setRollerVoltage(rollerVolts);
    io.setCenteringVoltage(centeringVolts);
    // 维护实际下发的控制模式与请求（recordOutput 用，非设备读回）。
    pivotControlMode = "MotionMagicVoltage";
    pivotPositionRequestRad = effectivePivotRad;
    rollerVoltsRequest = rollerVolts;
    centeringVoltsRequest = centeringVolts;
    recordOutputs();
  }

  private void setZeroOutput() {
    io.setPivotStop();
    io.setRollerStop();
    pivotControlMode = "Stop";
    pivotPositionRequestRad = Double.NaN;
    rollerVoltsRequest = 0.0;
    centeringVoltsRequest = 0.0;
  }

  private void recordOutputs() {
    Logger.recordOutput("Intake/PivotRequested", requestedPivot.name());
    Logger.recordOutput("Intake/PivotEffectiveRad", effectivePivotRad);
    Logger.recordOutput("Intake/RollerRequested", requestedRoller.name());
    Logger.recordOutput("Intake/PositionRad", inputs.positionRad);
    Logger.recordOutput("Intake/VelocityRadS", inputs.velocityRadS);
    // 日志记录设备读回电压，仅作诊断输入。
    Logger.recordOutput("Intake/Volts", inputs.appliedVolts);
    Logger.recordOutput("Intake/RollerVolts", inputs.rollerVolts);
    Logger.recordOutput("Intake/CenteringVolts", inputs.centeringVolts);
    // 实际下发的控制模式与请求（Subsystem 维护，非设备读回；REPLAY 重算）。
    Logger.recordOutput("Intake/PivotControlMode", pivotControlMode);
    Logger.recordOutput("Intake/PivotPositionRequest", pivotPositionRequestRad);
    Logger.recordOutput("Intake/RollerVoltsRequest", rollerVoltsRequest);
    Logger.recordOutput("Intake/CenteringVoltsRequest", centeringVoltsRequest);
    Logger.recordOutput("Intake/HasCoral", hasCoral());
    Logger.recordOutput("Intake/Connected", inputs.connected);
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

  public double centeringAngleRad() {
    return inputs.centeringAngleRad;
  }

  /** 最近一次请求的滚筒状态；停止输出后为 OFF。 */
  public RollerState requestedRoller() {
    return requestedRoller;
  }

  // linebreak：true=通/无料，false=挡/有料。
  public boolean hasCoral() {
    return !inputs.linebreak;
  }

  public boolean connected() {
    return inputs.connected;
  }

  // Down 且稳定：位置在 Down 容差内且速度低于阈值。
  public boolean isDownAndStable() {
    return Math.abs(inputs.positionRad - PivotState.DOWN.angleRad()) < config.toleranceRad()
        && Math.abs(inputs.velocityRadS) < config.settleVelocityRadS();
  }

  @Override
  public void close() {
    setZeroOutput();
    io.close();
  }
}
