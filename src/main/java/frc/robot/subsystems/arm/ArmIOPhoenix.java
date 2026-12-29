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
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.lib.hardware.ctre.TalonFXPower;
import frc.robot.lib.hardware.reset.AbsoluteEncoderReset;
import frc.robot.lib.hardware.reset.PositionReset;
import java.util.OptionalDouble;

/**
 * 手臂 Phoenix IO：pivot MotionMagicVoltage（native Arm_Cosine 重力）+ roller DutyCycleOut + CANcoder 校准。
 */
public class ArmIOPhoenix implements ArmIO, PositionReset.Device, AbsoluteEncoderReset.Encoder {
  protected final TalonFX pivotMotor;
  protected final TalonFX rollerMotor;
  protected final CANcoder absoluteEncoder;

  private final ArmConfig config;
  private final boolean configured;
  private final BaseStatusSignal positionSignal;
  private final BaseStatusSignal velocitySignal;
  private final BaseStatusSignal rollerSignal;
  private final BaseStatusSignal[] feedback;
  private final BaseStatusSignal[] supplies;

  private final AbsoluteEncoderReset reset;
  private final BaseStatusSignal encoderSignal;
  private double firstSample = Double.NaN;
  private double lastBeforeReset = Double.NaN;
  private boolean initialized;
  private final TalonFXPower pivot;
  private final TalonFXPower roller;
  private final MotionMagicVoltage pivotRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final DutyCycleOut rollerRequest = new DutyCycleOut(0).withEnableFOC(true);
  private final VoltageOut pivotStop = new VoltageOut(0).withEnableFOC(true);

  // pivot 信号：position（mechRot）、velocity、motorVoltage、statorCurrent。
  private boolean commandsOk = true;
  private double lastPivot = Double.NaN;
  private double lastRoller = Double.NaN;

  public ArmIOPhoenix(ArmConfig config, TalonFXLimitWriter writer) {
    this.config = config;
    pivotMotor = new TalonFX(config.pivotMotorId(), new CANBus());
    rollerMotor = new TalonFX(config.rollerMotorId(), new CANBus());
    absoluteEncoder = new CANcoder(config.cancoderId(), new CANBus());

    boolean ready = configure();
    positionSignal = pivotMotor.getPosition(false);
    velocitySignal = pivotMotor.getVelocity(false);
    rollerSignal = rollerMotor.getRotorPosition(false);

    // 此时模拟端尚未接线，首个有效样本统一从 updateInputs 读取。
    encoderSignal = absoluteEncoder.getAbsolutePosition(false);
    reset =
        new AbsoluteEncoderReset(
            this,
            this,
            new AbsoluteEncoderReset.Config(config.encoderRatio(), config.encoderOffsetRot()));
    pivot = new TalonFXPower(pivotMotor);
    roller = new TalonFXPower(rollerMotor);
    feedback =
        new BaseStatusSignal[] {
          positionSignal,
          velocitySignal,
          rollerSignal,
          encoderSignal,
          pivot.voltage,
          pivot.stator,
          roller.voltage,
          roller.stator
        };
    supplies = new BaseStatusSignal[] {pivot.supply, roller.supply};
    configured = ready && BaseStatusSignal.setUpdateFrequencyForAll(50, feedback).isOK();
    pivot.finishSetup(writer);
    roller.finishSetup(writer);
  }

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

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    boolean ok = BaseStatusSignal.refreshAll(feedback).isOK();
    BaseStatusSignal.refreshAll(supplies);
    pivot.readInputs(inputs, 0);
    roller.readInputs(inputs, 1);

    inputs.positionRad = positionSignal.getValueAsDouble() * 2 * Math.PI;
    inputs.velocityRadS = velocitySignal.getValueAsDouble() * 2 * Math.PI;
    inputs.appliedVolts = pivot.voltage.getValueAsDouble();
    inputs.statorCurrentAmps = pivot.stator.getValueAsDouble();
    inputs.rollerStatorCurrentAmps = roller.stator.getValueAsDouble();
    inputs.rollerAngleRad = rollerSignal.getValueAsDouble() * 2 * Math.PI;
    inputs.connected = configured && ok && commandsOk && pivot.connected() && roller.connected();

    inputs.rollerAppliedVolts = roller.voltage.getValueAsDouble();
    inputs.encoderRotations = positionRotations();
    // 只接受装配完成后发布的新帧。写零成功后还要等转子位置刷新。
    if (!initialized && inputs.connected) {
      if (reset.isInitialized()) {
        initialized = positionSignal.getTimestamp().getTime() > lastBeforeReset;
      } else {
        lastBeforeReset = positionSignal.getTimestamp().getTime();
        reset.update();
      }
    }
    inputs.initialized = initialized;
  }

  @Override
  public boolean refresh() {
    var timestamp = encoderSignal.getTimestamp();
    if (!encoderSignal.getStatus().isOK()
        || !timestamp.isValid()
        || timestamp.getLatency() > .1
        || !Double.isFinite(positionRotations())) {
      return false;
    }
    if (Double.isNaN(firstSample)) {
      firstSample = timestamp.getTime();
    }
    return timestamp.getTime() > firstSample;
  }

  @Override
  public double positionRotations() {
    return encoderSignal.getValueAsDouble();
  }

  @Override
  public boolean setPosition(double turns) {
    return pivotMotor.setPosition(turns).isOK();
  }

  @Override
  public double position() {
    return positionSignal.getValueAsDouble();
  }

  @Override
  public double velocity() {
    return velocitySignal.getValueAsDouble();
  }

  @Override
  public double statorCurrentAmps() {
    return pivot.stator.getValueAsDouble();
  }

  @Override
  public void setVoltage(double volts) {
    commandsOk &= pivotMotor.setControl(pivotStop.withOutput(volts)).isOK();
  }

  @Override
  public void setPivotPositionRad(double rad) {
    if (!initialized || lastPivot == rad) {
      return;
    }
    commandsOk &= pivotMotor.setControl(pivotRequest.withPosition(rad / (2 * Math.PI))).isOK();
    if (commandsOk) {
      lastPivot = rad;
    }
  }

  @Override
  public void setPivotStop() {
    if (Double.isNaN(lastPivot) && commandsOk) {
      return;
    }
    commandsOk = pivotMotor.setControl(pivotStop.withOutput(0)).isOK();
    lastPivot = Double.NaN;
  }

  @Override
  public void setRollerDutyCycle(double output) {
    if (lastRoller == output && commandsOk) {
      return;
    }
    commandsOk &= rollerMotor.setControl(rollerRequest.withOutput(output)).isOK();
    if (commandsOk) {
      lastRoller = output;
    }
  }

  @Override
  public void setRollerStop() {
    setRollerDutyCycle(0);
  }

  @Override
  public void setSupplyLimits(OptionalDouble cap) {
    pivot.setSupplyLimit(cap);
    roller.setSupplyLimit(cap);
  }

  @Override
  public void close() {
    pivot.close();
    roller.close();
    pivotMotor.close();
    rollerMotor.close();
    absoluteEncoder.close();
  }
}
