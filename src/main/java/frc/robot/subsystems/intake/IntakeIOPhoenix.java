// intake Phoenix IO：创建 TalonFX pivot+roller+centering，配置 MotionMagicVoltage。
// roller/centering 用 VoltageOut，linebreak DIO1 是真实传感器输入。SIM 子类继承复用。
package frc.robot.subsystems.intake;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.wpilib.hardware.discrete.DigitalInput;

/** intake Phoenix IO：pivot MotionMagicVoltage + roller/centering VoltageOut + linebreak DIO。 */
public class IntakeIOPhoenix implements IntakeIO {
  protected final TalonFX pivotMotor;
  protected final TalonFX rollerMotor;
  protected final TalonFX centeringMotor;
  protected final DigitalInput linebreak;
  protected final IntakeConfig config;
  // 装配健康：apply 与设频均成功才为 true。
  protected boolean healthy;
  // 请求健康按电机分别存：pivot/roller/centering 各自独立，某电机失败不被另一成功覆盖。
  // connected 为三者合取；对应停止成功恢复对应健康。去重只缓存接受的请求。
  protected boolean pivotRequestHealthy = true;
  protected boolean rollerRequestHealthy = true;
  protected boolean centeringRequestHealthy = true;

  // 请求实例复用，FOC 显式 true。
  private final MotionMagicVoltage pivotRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut pivotStop = new VoltageOut(0).withEnableFOC(true);
  private final VoltageOut rollerRequest = new VoltageOut(0).withEnableFOC(true);
  private final VoltageOut centeringRequest = new VoltageOut(0).withEnableFOC(true);

  // pivot 信号。
  private final BaseStatusSignal pivotPositionSignal;
  private final BaseStatusSignal pivotVelocitySignal;
  private final BaseStatusSignal pivotMotorVoltageSignal;
  private final BaseStatusSignal pivotStatorCurrentSignal;
  // roller/centering 信号。
  private final BaseStatusSignal rollerVoltageSignal;
  private final BaseStatusSignal rollerRotorPositionSignal;
  private final BaseStatusSignal centeringVoltageSignal;
  private final BaseStatusSignal centeringRotorPositionSignal;

  // 常驻请求去重：roller/centering 固定电压不每周期重复 setControl。控制模式/请求由 Subsystem 维护并 recordOutput。
  private double lastPivotTarget = Double.NaN;
  private boolean pivotStopped = true;
  private double lastRollerVolts = Double.NaN;
  private double lastCenteringVolts = Double.NaN;

  public IntakeIOPhoenix(IntakeConfig config) {
    this.config = config;
    pivotMotor = new TalonFX(config.pivotMotorId(), new CANBus());
    rollerMotor = new TalonFX(config.rollerMotorId(), new CANBus());
    centeringMotor = new TalonFX(config.centeringMotorId(), new CANBus());
    linebreak = new DigitalInput(config.linebreakChannel());
    healthy = configure();
    pivotPositionSignal = pivotMotor.getPosition();
    pivotVelocitySignal = pivotMotor.getVelocity();
    pivotMotorVoltageSignal = pivotMotor.getMotorVoltage();
    pivotStatorCurrentSignal = pivotMotor.getStatorCurrent();
    rollerVoltageSignal = rollerMotor.getMotorVoltage();
    rollerRotorPositionSignal = rollerMotor.getRotorPosition();
    centeringVoltageSignal = centeringMotor.getMotorVoltage();
    centeringRotorPositionSignal = centeringMotor.getRotorPosition();
    StatusCode freqStatus =
        BaseStatusSignal.setUpdateFrequencyForAll(
            50,
            pivotPositionSignal,
            pivotVelocitySignal,
            pivotMotorVoltageSignal,
            pivotStatorCurrentSignal,
            rollerVoltageSignal,
            rollerRotorPositionSignal,
            centeringVoltageSignal,
            centeringRotorPositionSignal);
    if (!freqStatus.isOK()) {
      healthy = false;
    }
  }

  private boolean configure() {
    var pivotCfg = new TalonFXConfiguration();
    pivotCfg.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    pivotCfg.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    // SensorToMechanismRatio=75.7202：rotor 转数 → 机构转数。
    pivotCfg.Feedback.SensorToMechanismRatio = config.gearing();
    // 1778 Slot0：kP=160 V/rot, kG=0。
    pivotCfg.Slot0.kP = config.kPVoltsPerRot();
    // MM 参数从 Config（1778：cruise 2 rps, accel 200 rps², jerk 2000）。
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

    // roller/centering 配 Inverted（1778 Clockwise_Positive）+ 电流限制（从 Config）。
    var rollerCfg = new TalonFXConfiguration();
    rollerCfg.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    rollerCfg.CurrentLimits =
        new CurrentLimitsConfigs()
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(config.rollerStatorCurrentLimitAmps());
    StatusCode rollerStatus = rollerMotor.getConfigurator().apply(rollerCfg);
    StatusCode centeringStatus = centeringMotor.getConfigurator().apply(rollerCfg);

    return pivotStatus.isOK() && rollerStatus.isOK() && centeringStatus.isOK();
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    StatusCode refreshStatus =
        BaseStatusSignal.refreshAll(
            pivotPositionSignal,
            pivotVelocitySignal,
            pivotMotorVoltageSignal,
            pivotStatorCurrentSignal,
            rollerVoltageSignal,
            rollerRotorPositionSignal,
            centeringVoltageSignal,
            centeringRotorPositionSignal);
    // 机构转数 → 弧度在 IO 边界一次换算。
    double mechRot = pivotPositionSignal.getValueAsDouble();
    inputs.positionRad = mechRot * 2.0 * Math.PI;
    inputs.velocityRadS = pivotVelocitySignal.getValueAsDouble() * 2.0 * Math.PI;
    inputs.appliedVolts = pivotMotorVoltageSignal.getValueAsDouble();
    // linebreak：DIO 低有效，true=通/无料，false=挡/有料。
    inputs.linebreak = linebreak.get();
    inputs.rollerVolts = rollerVoltageSignal.getValueAsDouble();
    inputs.centeringVolts = centeringVoltageSignal.getValueAsDouble();
    inputs.rollerAngleRad = rollerRotorPositionSignal.getValueAsDouble() * 2.0 * Math.PI;
    inputs.centeringAngleRad = centeringRotorPositionSignal.getValueAsDouble() * 2.0 * Math.PI;
    inputs.connected =
        healthy
            && refreshStatus.isOK()
            && pivotPositionSignal.getStatus().isOK()
            && rollerVoltageSignal.getStatus().isOK()
            && centeringVoltageSignal.getStatus().isOK()
            && pivotRequestHealthy
            && rollerRequestHealthy
            && centeringRequestHealthy;
  }

  @Override
  public void setPivotPositionRad(double rad) {
    if (rad == lastPivotTarget && !pivotStopped) {
      return;
    }
    double mechRot = rad / (2.0 * Math.PI);
    StatusCode status = pivotMotor.setControl(pivotRequest.withPosition(mechRot));
    if (!status.isOK()) {
      // 失败只影响 pivot 健康，不覆盖 roller/centering 健康；去重不缓存失败请求。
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
  public void setRollerVoltage(double volts) {
    if (volts == lastRollerVolts) {
      return;
    }
    StatusCode status = rollerMotor.setControl(rollerRequest.withOutput(volts));
    if (!status.isOK()) {
      // 失败只影响 roller 健康，不覆盖 pivot/centering 健康；去重不缓存失败请求。
      rollerRequestHealthy = false;
      return;
    }
    rollerRequestHealthy = true;
    lastRollerVolts = volts;
  }

  @Override
  public void setCenteringVoltage(double volts) {
    if (volts == lastCenteringVolts) {
      return;
    }
    StatusCode status = centeringMotor.setControl(centeringRequest.withOutput(volts));
    if (!status.isOK()) {
      // 失败只影响 centering 健康，不覆盖 pivot/roller 健康；去重不缓存失败请求。
      centeringRequestHealthy = false;
      return;
    }
    centeringRequestHealthy = true;
    lastCenteringVolts = volts;
  }

  @Override
  public void setRollerStop() {
    // 恢复每台零输出去重：非零或不健康时重发零输出，成功恢复对应健康并缓存零输出。
    if (lastRollerVolts != 0.0 || !rollerRequestHealthy) {
      StatusCode rollerStatus = rollerMotor.setControl(rollerRequest.withOutput(0));
      if (!rollerStatus.isOK()) {
        rollerRequestHealthy = false;
      } else {
        rollerRequestHealthy = true;
        lastRollerVolts = 0.0;
      }
    }
    if (lastCenteringVolts != 0.0 || !centeringRequestHealthy) {
      StatusCode centeringStatus = centeringMotor.setControl(centeringRequest.withOutput(0));
      if (!centeringStatus.isOK()) {
        centeringRequestHealthy = false;
      } else {
        centeringRequestHealthy = true;
        lastCenteringVolts = 0.0;
      }
    }
  }

  @Override
  public void close() {
    pivotMotor.close();
    rollerMotor.close();
    centeringMotor.close();
    linebreak.close();
  }
}
