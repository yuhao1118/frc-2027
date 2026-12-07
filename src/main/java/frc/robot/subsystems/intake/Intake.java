// intake 唯一资源持有者：pivot 状态机 + roller/centering 电压控制 + linebreak 物料检测。
// Superstructure 写 requestedPivot/Roller，MotionConstrainer 每周期写 effectivePivotRad；
// updateControl 把 effective 目标交给 Phoenix IO（MotionMagicVoltage），不做自行计算位置 PID。
package frc.robot.subsystems.intake;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;

/** intake 子系统：pivot 位置目标输出 + roller/centering 电压控制 + hasCoral=!linebreak + isDownAndStable。 */
public final class Intake extends SubsystemBase implements AutoCloseable {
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
  private final DoubleSupplier clock;
  private final BooleanSupplier enabled;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

  private PivotState requestedPivot = PivotState.UP;
  private double effectivePivotRad = 0.0;
  private RollerState requestedRoller = RollerState.OFF;
  private boolean stopPending = true;
  // 实际下发的控制模式与请求（Subsystem 维护并 recordOutput，不放 Inputs；REPLAY 重算）。
  private String pivotControlMode = "Stop";
  private double pivotPositionRequestRad = Double.NaN;
  private double rollerVoltsRequest = 0.0;
  private double centeringVoltsRequest = 0.0;

  public Intake(IntakeIO io, IntakeConfig config, DoubleSupplier clock, BooleanSupplier enabled) {
    this.io = io;
    this.config = config;
    this.clock = clock;
    this.enabled = enabled;
  }

  public void setRequestedPivot(PivotState state) {
    requestedPivot = state;
    effectivePivotRad = state.angleRad();
  }

  public void setRequestedRoller(RollerState state) {
    requestedRoller = state;
  }

  public void setEffectivePivotRad(double rad) {
    effectivePivotRad = Math.clamp(rad, config.minRad(), config.maxRad());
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

  public void updateControl() {
    if (!enabled.getAsBoolean() || !inputs.connected) {
      // 断连/禁用：零输出同时 actual roller 归 Off。
      requestedRoller = RollerState.OFF;
      setZeroOutput();
      recordOutputs();
      return;
    }
    // pivot 位置目标交给 Phoenix IO（MotionMagicVoltage），roller/centering 用 VoltageOut。
    io.setPivotPositionRad(effectivePivotRad);
    double rollerVolts = requestedRoller.rollerVolts();
    double centeringVolts = requestedRoller.centeringVolts();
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

  public PivotState requestedPivot() {
    return requestedPivot;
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

  public double centeringAngleRad() {
    return inputs.centeringAngleRad;
  }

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

  public void stop() {
    stopPending = true;
    requestedRoller = RollerState.OFF;
    setZeroOutput();
  }

  @Override
  public void close() {
    setZeroOutput();
    io.close();
    CommandScheduler.getInstance().unregisterSubsystem(this);
  }
}
