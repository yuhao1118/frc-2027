// 手臂 Phoenix IO：创建 TalonFX pivot+roller+CANcoder，配置 MotionMagicVoltage（native Arm_Cosine 重力）。
// CANcoder 仅启动校准用（motor.setPosition），不是 Remote/Fused 反馈。SIM 子类继承复用。
package frc.robot.subsystems.arm;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

/**
 * 手臂 Phoenix IO：pivot MotionMagicVoltage（native Arm_Cosine 重力）+ roller DutyCycleOut + CANcoder 校准。
 */
public class ArmIOPhoenix implements ArmIO {
  protected final TalonFX pivotMotor;
  protected final TalonFX rollerMotor;
  protected final CANcoder absoluteEncoder;
  protected final ArmConfig config;
  // 装配健康：apply 与设频均成功才为 true。
  protected boolean healthy;
  // 请求健康按电机分别存：pivot/roller 各自独立，某电机失败不被另一成功覆盖。
  // connected 为两者合取；对应停止成功恢复对应健康。去重只缓存接受的请求。
  protected boolean pivotRequestHealthy = true;
  protected boolean rollerRequestHealthy = true;
  // 校准完成才允许位置控制（SIM 需先回填 raw 再校准）。
  protected boolean calibrated;

  // 请求实例复用，FOC 显式 true。MM 固定目标，不每周期 withFeedForward。
  private final MotionMagicVoltage pivotRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final DutyCycleOut rollerRequest = new DutyCycleOut(0).withEnableFOC(true);
  private final VoltageOut pivotStop = new VoltageOut(0).withEnableFOC(true);

  // pivot 信号：position（mechRot）、velocity、motorVoltage、statorCurrent。
  private final BaseStatusSignal pivotPositionSignal;
  private final BaseStatusSignal pivotVelocitySignal;
  private final BaseStatusSignal pivotMotorVoltageSignal;
  private final BaseStatusSignal pivotStatorCurrentSignal;
  // roller 信号：motorVoltage、statorCurrent、rotorPosition（角度）。
  private final BaseStatusSignal rollerVoltageSignal;
  private final BaseStatusSignal rollerCurrentSignal;
  private final BaseStatusSignal rollerRotorPositionSignal;
  // CANcoder position 信号（启动校准用），显式设频。SIM 子类需访问以判断信号已发布回填值。
  protected final BaseStatusSignal cancoderPositionSignal;

  // 去重：固定目标不每周期重复 setControl。控制模式/请求由 Subsystem 维护并 recordOutput，不放 Inputs。
  private double lastPivotTarget = Double.NaN;
  private boolean pivotStopped = true;
  private double lastRollerDuty = Double.NaN;
  private boolean rollerStopped = true;

  public ArmIOPhoenix(ArmConfig config) {
    this.config = config;
    pivotMotor = new TalonFX(config.pivotMotorId(), new CANBus());
    rollerMotor = new TalonFX(config.rollerMotorId(), new CANBus());
    absoluteEncoder = new CANcoder(config.cancoderId(), new CANBus());
    healthy = configure();
    pivotPositionSignal = pivotMotor.getPosition();
    pivotVelocitySignal = pivotMotor.getVelocity();
    pivotMotorVoltageSignal = pivotMotor.getMotorVoltage();
    pivotStatorCurrentSignal = pivotMotor.getStatorCurrent();
    rollerVoltageSignal = rollerMotor.getMotorVoltage();
    rollerCurrentSignal = rollerMotor.getStatorCurrent();
    rollerRotorPositionSignal = rollerMotor.getRotorPosition();
    cancoderPositionSignal = absoluteEncoder.getPosition();
    StatusCode freqStatus =
        BaseStatusSignal.setUpdateFrequencyForAll(
            50,
            pivotPositionSignal,
            pivotVelocitySignal,
            pivotMotorVoltageSignal,
            pivotStatorCurrentSignal,
            rollerVoltageSignal,
            rollerCurrentSignal,
            rollerRotorPositionSignal,
            cancoderPositionSignal);
    if (!freqStatus.isOK()) {
      healthy = false;
    }
  }

  // 装配期完整 apply：Slot0 用 Arm_Cosine native 重力（kG=0.33, offset=-0.25）。
  private boolean configure() {
    var pivotCfg = new TalonFXConfiguration();
    pivotCfg.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    pivotCfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    // SensorToMechanismRatio=67.5：rotor 转数 → 机构转数，弧度换算在 IO 边界。
    pivotCfg.Feedback.SensorToMechanismRatio = config.gearing();
    // Slot0：kP/kV/kG 从 Config，native Arm_Cosine 重力（native 按实际 position 计算 sin(θ)，不需外部
    // withFeedForward）。
    pivotCfg.Slot0.kP = config.kPVoltsPerRot();
    pivotCfg.Slot0.kV = config.kVVoltsPerRotPerSec();
    pivotCfg.Slot0.kG = config.kGVolts();
    pivotCfg.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
    pivotCfg.Slot0.GravityArmPositionOffset = config.gravityArmPositionOffsetRot();
    // MM 参数从 Config（1778：cruise 2 rps, accel 4.5 rps², jerk 9999）。
    pivotCfg.MotionMagic.MotionMagicCruiseVelocity = config.pivotMmCruiseRps();
    pivotCfg.MotionMagic.MotionMagicAcceleration = config.pivotMmAccelRps2();
    pivotCfg.MotionMagic.MotionMagicJerk = config.pivotMmJerkRps3();
    // 电流限制从 Config（1778：stator 70A, supply 50A）。
    pivotCfg.CurrentLimits =
        new CurrentLimitsConfigs()
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(config.pivotStatorCurrentLimitAmps())
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(config.pivotSupplyCurrentLimitAmps());

    StatusCode pivotStatus = pivotMotor.getConfigurator().apply(pivotCfg);

    // roller 仅配电流限制（从 Config），Inverted 继承默认。
    var rollerCfg = new TalonFXConfiguration();
    rollerCfg.CurrentLimits =
        new CurrentLimitsConfigs()
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(config.rollerStatorCurrentLimitAmps());
    StatusCode rollerStatus = rollerMotor.getConfigurator().apply(rollerCfg);

    return pivotStatus.isOK() && rollerStatus.isOK();
  }

  /**
   * 启动校准：刷新 CANcoder 缓存后读 position，计算 closeClampedPosition，调 motor.setPosition。 SIM 子类需先回填
   * CANcoder/rotor raw 位置再调用此方法，避免信号未发布读 0 或 setPosition 叠加偏移。
   *
   * <p>REAL 与 SIM 共用此方法：REAL 在首个 updateInputs 周期调用，CANcoder 已有真实值；SIM 先回填 raw 再调用。 校准完成前
   * setPivotPositionRad 不下发位置请求，避免基于未校准位置的错误命令。
   */
  protected StatusCode calibrateFromAbsoluteEncoder() {
    // 刷新 CANcoder 缓存，确保读到的不是未发布的 0。
    StatusCode refreshStatus = BaseStatusSignal.refreshAll(cancoderPositionSignal);
    if (!refreshStatus.isOK()) {
      return refreshStatus;
    }
    double encoderRaw = cancoderPositionSignal.getValueAsDouble();
    double offset = encoderRaw - config.encoderOffsetRot();
    // 规范到 ±0.5。
    while (offset < -0.5) offset += 1.0;
    while (offset > 0.5) offset -= 1.0;
    // armMechRot = offset × encoderRatio（2.2222 = arm rot / encoder rot）。
    double armMechRot = offset * config.encoderRatio();
    // setPosition 设置机构转数（Phoenix 内部按 SensorToMechanismRatio 换算转子偏移）。
    StatusCode setPositionStatus = pivotMotor.setPosition(armMechRot);
    if (setPositionStatus.isOK()) {
      calibrated = true;
    }
    return setPositionStatus;
  }

  /** SIM 子类回填初始 raw rotor/CANcoder 位置；REAL 无操作（CANcoder 已有真实值）。 */
  protected void prepareCalibration() {}

  /**
   * 校准前置条件：SIM 子类重写为检查 CANcoder 信号已发布回填值（非默认 0）；REAL 默认 true。 等待条件放在此共同校准入口，避免 updateInputs
   * 的等待失败分支调用 super.updateInputs 时立刻执行校准。
   */
  protected boolean calibrationSignalReady() {
    return true;
  }

  /** SIM 子类检查 CANcoder 信号是否已发布回填值（非默认 0）。 */
  protected double cachedCancoderRaw() {
    return cancoderPositionSignal.getValueAsDouble();
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    // 启动校准：REAL 在首周期读真实 CANcoder 值校准；SIM 由子类先回填 raw 再触发。
    // 等待条件放在共同校准入口：calibrationSignalReady 为 false 时跳过校准，仅刷新信号读取。
    // 校准完成前不下发位置请求（setPivotPositionRad 被 calibrated 门控）。
    if (!calibrated) {
      prepareCalibration();
      if (calibrationSignalReady()) {
        calibrateFromAbsoluteEncoder();
      }
    }
    StatusCode refreshStatus =
        BaseStatusSignal.refreshAll(
            pivotPositionSignal,
            pivotVelocitySignal,
            pivotMotorVoltageSignal,
            pivotStatorCurrentSignal,
            rollerVoltageSignal,
            rollerCurrentSignal,
            rollerRotorPositionSignal);
    // 机构转数 → 弧度在 IO 边界一次换算。Inputs 只含设备反馈，控制模式/请求由 Subsystem 维护。
    double mechRot = pivotPositionSignal.getValueAsDouble();
    inputs.positionRad = mechRot * 2.0 * Math.PI;
    inputs.velocityRadS = pivotVelocitySignal.getValueAsDouble() * 2.0 * Math.PI;
    inputs.appliedVolts = pivotMotorVoltageSignal.getValueAsDouble();
    inputs.rollerStatorCurrentAmps = rollerCurrentSignal.getValueAsDouble();
    inputs.rollerAppliedVolts = rollerVoltageSignal.getValueAsDouble();
    // roller 角度：rotor 转数 → 弧度。
    inputs.rollerAngleRad = rollerRotorPositionSignal.getValueAsDouble() * 2.0 * Math.PI;
    inputs.connected =
        healthy
            && refreshStatus.isOK()
            && pivotPositionSignal.getStatus().isOK()
            && rollerCurrentSignal.getStatus().isOK()
            && pivotRequestHealthy
            && rollerRequestHealthy;
  }

  @Override
  public void setPivotPositionRad(double rad) {
    // 校准完成前不下发位置请求，避免基于未校准位置的错误命令。
    if (!calibrated) {
      return;
    }
    if (rad == lastPivotTarget && !pivotStopped) {
      return;
    }
    double mechRot = rad / (2.0 * Math.PI);
    // native Arm_Cosine 按 actual position 计算重力前馈，不需外部 withFeedForward。
    StatusCode status = pivotMotor.setControl(pivotRequest.withPosition(mechRot));
    if (!status.isOK()) {
      // 失败只影响 pivot 健康，不覆盖 roller 健康；去重不缓存失败请求。
      pivotRequestHealthy = false;
      return;
    }
    pivotRequestHealthy = true;
    lastPivotTarget = rad;
    pivotStopped = false;
  }

  @Override
  public void setPivotStop() {
    // 未停或 pivot 不健康时重发 stop，成功恢复 pivot 健康。
    if (!pivotStopped || !pivotRequestHealthy) {
      StatusCode status = pivotMotor.setControl(pivotStop.withOutput(0));
      if (!status.isOK()) {
        pivotRequestHealthy = false;
        return;
      }
      pivotRequestHealthy = true;
      pivotStopped = true;
      lastPivotTarget = Double.NaN;
    }
  }

  @Override
  public void setRollerDutyCycle(double duty) {
    if (duty == lastRollerDuty && !rollerStopped) {
      return;
    }
    StatusCode status = rollerMotor.setControl(rollerRequest.withOutput(duty));
    if (!status.isOK()) {
      // 失败只影响 roller 健康，不覆盖 pivot 健康；去重不缓存失败请求。
      rollerRequestHealthy = false;
      return;
    }
    rollerRequestHealthy = true;
    lastRollerDuty = duty;
    rollerStopped = false;
  }

  @Override
  public void setRollerStop() {
    // 未停或 roller 不健康时重发 stop，成功恢复 roller 健康。
    if (!rollerStopped || !rollerRequestHealthy) {
      StatusCode status = rollerMotor.setControl(rollerRequest.withOutput(0));
      if (!status.isOK()) {
        rollerRequestHealthy = false;
        return;
      }
      rollerRequestHealthy = true;
      rollerStopped = true;
      lastRollerDuty = Double.NaN;
    }
  }

  @Override
  public void close() {
    pivotMotor.close();
    rollerMotor.close();
    absoluteEncoder.close();
  }
}
