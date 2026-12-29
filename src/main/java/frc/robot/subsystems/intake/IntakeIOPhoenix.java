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
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.lib.hardware.ctre.TalonFXPower;
import java.util.OptionalDouble;
import org.wpilib.hardware.discrete.DigitalInput;

/** intake Phoenix IO：pivot MotionMagicVoltage + roller/centering VoltageOut + linebreak DIO。 */
public class IntakeIOPhoenix implements IntakeIO {
  protected final TalonFX pivotMotor;
  protected final TalonFX rollerMotor;
  protected final TalonFX centeringMotor;
  protected final DigitalInput linebreak;

  private final IntakeConfig config;
  private final boolean configured;
  private final BaseStatusSignal positionSignal;
  private final BaseStatusSignal velocitySignal;
  private final BaseStatusSignal rollerSignal;
  private final BaseStatusSignal[] feedback;
  private final BaseStatusSignal[] supplies;
  private final BaseStatusSignal centeringSignal;
  private final TalonFXPower pivot;
  private final TalonFXPower roller;
  private final TalonFXPower centering;
  private final MotionMagicVoltage pivotRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut pivotStop = new VoltageOut(0).withEnableFOC(true);
  private final VoltageOut rollerRequest = new VoltageOut(0).withEnableFOC(true);
  private final VoltageOut centeringRequest = new VoltageOut(0).withEnableFOC(true);

  // pivot 信号。
  private boolean commandsOk = true;
  private double lastPivot = Double.NaN;
  private double lastRoller = Double.NaN;
  private double lastCentering = Double.NaN;

  public IntakeIOPhoenix(IntakeConfig config, TalonFXLimitWriter writer) {
    this.config = config;
    pivotMotor = new TalonFX(config.pivotMotorId(), new CANBus());
    rollerMotor = new TalonFX(config.rollerMotorId(), new CANBus());
    centeringMotor = new TalonFX(config.centeringMotorId(), new CANBus());
    linebreak = new DigitalInput(config.linebreakChannel());

    boolean ready = configure();
    positionSignal = pivotMotor.getPosition(false);
    velocitySignal = pivotMotor.getVelocity(false);
    rollerSignal = rollerMotor.getRotorPosition(false);
    centeringSignal = centeringMotor.getRotorPosition(false);
    pivot = new TalonFXPower(pivotMotor);
    roller = new TalonFXPower(rollerMotor);
    centering = new TalonFXPower(centeringMotor);
    feedback =
        new BaseStatusSignal[] {
          positionSignal,
          velocitySignal,
          rollerSignal,
          centeringSignal,
          pivot.voltage,
          pivot.stator,
          roller.voltage,
          roller.stator,
          centering.voltage,
          centering.stator
        };
    supplies = new BaseStatusSignal[] {pivot.supply, roller.supply, centering.supply};
    configured = ready && BaseStatusSignal.setUpdateFrequencyForAll(50, feedback).isOK();
    pivot.finishSetup(writer);
    roller.finishSetup(writer);
    centering.finishSetup(writer);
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
    boolean ok = BaseStatusSignal.refreshAll(feedback).isOK();
    BaseStatusSignal.refreshAll(supplies);
    pivot.readInputs(inputs, 0);
    roller.readInputs(inputs, 1);
    centering.readInputs(inputs, 2);

    inputs.positionRad = positionSignal.getValueAsDouble() * 2 * Math.PI;
    inputs.velocityRadS = velocitySignal.getValueAsDouble() * 2 * Math.PI;
    inputs.appliedVolts = pivot.voltage.getValueAsDouble();
    inputs.statorCurrentAmps = pivot.stator.getValueAsDouble();
    inputs.rollerStatorCurrentAmps = roller.stator.getValueAsDouble();
    inputs.rollerAngleRad = rollerSignal.getValueAsDouble() * 2 * Math.PI;
    inputs.connected =
        configured
            && ok
            && commandsOk
            && pivot.connected()
            && roller.connected()
            && centering.connected();

    inputs.linebreak = linebreak.get();
    inputs.rollerVolts = roller.voltage.getValueAsDouble();
    inputs.centeringVolts = centering.voltage.getValueAsDouble();
    inputs.centeringStatorCurrentAmps = centering.stator.getValueAsDouble();
    inputs.centeringAngleRad = centeringSignal.getValueAsDouble() * 2 * Math.PI;
  }

  @Override
  public void setPivotPositionRad(double rad) {
    if (lastPivot == rad) {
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
  public void setRollerVoltage(double output) {
    if (lastRoller == output && commandsOk) {
      return;
    }
    commandsOk &= rollerMotor.setControl(rollerRequest.withOutput(output)).isOK();
    if (commandsOk) {
      lastRoller = output;
    }
  }

  @Override
  public void setCenteringVoltage(double output) {
    if (lastCentering == output && commandsOk) {
      return;
    }
    commandsOk &= centeringMotor.setControl(centeringRequest.withOutput(output)).isOK();
    if (commandsOk) {
      lastCentering = output;
    }
  }

  @Override
  public void setRollerStop() {
    setRollerVoltage(0);
    setCenteringVoltage(0);
  }

  @Override
  public void setSupplyLimits(OptionalDouble cap) {
    pivot.setSupplyLimit(cap);
    roller.setSupplyLimit(cap);
    centering.setSupplyLimit(cap);
  }

  @Override
  public void close() {
    pivot.close();
    roller.close();
    centering.close();
    pivotMotor.close();
    rollerMotor.close();
    centeringMotor.close();
    linebreak.close();
  }
}
