// 电梯真实 IO：创建 leader 和 follower 两台 TalonFX，用 Motion Magic 做位置闭环。
// 米与机构转数的换算在 IO 边界完成；仿真 IO 继承这里，复用配置、请求和信号读取。
// 复位的判定、计时和写入零点在 LimitReset 里，这里只实现它需要的设备访问。
package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.lib.hardware.ctre.TalonFXPower;
import frc.robot.lib.hardware.reset.LimitReset;
import frc.robot.lib.hardware.reset.PositionReset;
import java.util.OptionalDouble;

/** 电梯 Phoenix IO：leader 带一台反向的 follower，位置闭环用 MotionMagicVoltage。 */
public class ElevatorIOPhoenix implements ElevatorIO, PositionReset.Device {
  protected final TalonFX leader;
  protected final TalonFX follower;
  protected final ElevatorConfig config;

  // 请求实例复用：withX 修改自身，不每周期新建。团队默认 Pro 授权，FOC 显式开启。
  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut stopRequest = new VoltageOut(0).withEnableFOC(true);

  private final BaseStatusSignal positionSignal;
  private final BaseStatusSignal velocitySignal;
  private final TalonFXPower leaderPower;
  private final TalonFXPower followerPower;

  // 装配是否成功：配置写入、follower 请求和信号设频都成功。
  private final boolean configured;

  // 去重：目标不变时不重复下发；stopped 表示当前是零输出。
  private double lastPositionTarget = Double.NaN;
  private boolean stopped = true;

  // 复位：判定、计时和写入零点在 LimitReset 里；开环输出复用同一个请求实例。
  private final VoltageOut calibrationRequest = new VoltageOut(0).withEnableFOC(true);
  private final LimitReset reset;

  public ElevatorIOPhoenix(ElevatorConfig config, TalonFXLimitWriter limitWriter) {
    this.config = config;
    leader = new TalonFX(config.leaderMotorId(), new CANBus());
    follower = new TalonFX(config.followerMotorId(), new CANBus());
    StatusCode leaderConfigStatus = leader.getConfigurator().apply(configuration());
    StatusCode followerConfigStatus = follower.getConfigurator().apply(configuration());

    // follower 是常驻请求，只下发一次。
    StatusCode followerRequestStatus =
        follower.setControl(new Follower(leader.getDeviceID(), MotorAlignmentValue.Opposed));
    positionSignal = leader.getPosition();
    velocitySignal = leader.getVelocity();
    leaderPower = new TalonFXPower(leader);
    followerPower = new TalonFXPower(follower);

    // Follower 依赖主机的 MotorVoltage 持续发布。
    StatusCode frequencyStatus =
        BaseStatusSignal.setUpdateFrequencyForAll(
            50,
            positionSignal,
            velocitySignal,
            leaderPower.voltage,
            leaderPower.stator,
            followerPower.voltage,
            followerPower.stator);
    leaderPower.finishSetup(limitWriter);
    followerPower.finishSetup(limitWriter);
    configured =
        leaderConfigStatus.isOK()
            && followerConfigStatus.isOK()
            && followerRequestStatus.isOK()
            && frequencyStatus.isOK();

    // 设备就绪后再创建复位：它通过这个类实现的 Device 方法访问电机。
    reset = new LimitReset(this, config.limitReset());
  }

  // 装配期完整写入的配置；米单位的增益在这里换算成 TalonFX 的单位。
  private TalonFXConfiguration configuration() {
    var configs = new TalonFXConfiguration();
    configs.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    configs.MotorOutput.NeutralMode = NeutralModeValue.Brake;

    // 转数关系用配置比率表达，米的换算不进配置。
    configs.Feedback.SensorToMechanismRatio = config.gearing();

    // kP 从 V/m 换算到 V/机构转数，kG 保持 V。
    configs.Slot0.kP = config.kPVoltsPerMeter() * config.metersPerMechRotation();
    configs.Slot0.kG = config.kGVolts();
    configs.Slot0.GravityType = GravityTypeValue.Elevator_Static;

    // Motion Magic 的速度和加速度换算到机构转数每秒。
    configs.MotionMagic.MotionMagicCruiseVelocity =
        config.mmCruiseMps() / config.metersPerMechRotation();
    configs.MotionMagic.MotionMagicAcceleration =
        config.mmAccelMps2() / config.metersPerMechRotation();
    configs.CurrentLimits =
        new CurrentLimitsConfigs()
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(config.statorCurrentLimitAmps())
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLimit(config.supplyCurrentLimitAmps());

    return configs;
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    StatusCode refreshStatus =
        BaseStatusSignal.refreshAll(
            positionSignal,
            velocitySignal,
            leaderPower.voltage,
            leaderPower.stator,
            followerPower.voltage,
            followerPower.stator);
    inputs.positionMeters = position();
    inputs.velocityMps = velocity();
    inputs.appliedVolts = leaderPower.voltage.getValueAsDouble();
    inputs.statorCurrentAmps = leaderPower.stator.getValueAsDouble();
    inputs.followerVolts = followerPower.voltage.getValueAsDouble();
    inputs.followerStatorCurrentAmps = followerPower.stator.getValueAsDouble();
    inputs.initialized = reset.isInitialized();
    inputs.resetTimedOut = reset.isTimedOut();
    inputs.connected = configured && refreshStatus.isOK();

    // 供电采样失败只影响配电摘要，不改变复位与运动健康判据。
    BaseStatusSignal.refreshAll(leaderPower.supply, followerPower.supply);
    leaderPower.readInputs(inputs, 0);
    followerPower.readInputs(inputs, 1);
  }

  @Override
  public void setSupplyLimits(OptionalDouble cap) {
    leaderPower.setSupplyLimit(cap);
    followerPower.setSupplyLimit(cap);
  }

  // ===== PositionReset.Device：堵转复位需要的设备访问，每个方法一行 =====
  // 主从跟随留在这里：只驱动 leader，follower 靠 Follower 请求跟随；电流和速度读 leader 的信号。

  @Override
  public void setVoltage(double volts) {
    leader.setControl(calibrationRequest.withOutput(volts));
  }

  @Override
  public boolean setPosition(double meters) {
    return leader.setPosition(meters / config.metersPerMechRotation()).isOK();
  }

  @Override
  public double position() {
    return positionSignal.getValueAsDouble() * config.metersPerMechRotation();
  }

  @Override
  public double velocity() {
    return velocitySignal.getValueAsDouble() * config.metersPerMechRotation();
  }

  @Override
  public double statorCurrentAmps() {
    return leaderPower.stator.getValueAsDouble();
  }

  /** 推进堵转复位：判定在 LimitReset 里。 */
  @Override
  public void reset() {
    reset.update();

    // 复位期间不是零输出：之后的停止要真正下发零电压。
    stopped = false;
    lastPositionTarget = Double.NaN;
  }

  @Override
  public void setPositionMeters(double meters) {
    if (meters == lastPositionTarget && !stopped) {
      return;
    }

    double mechanismRotations = meters / config.metersPerMechRotation();
    leader.setControl(positionRequest.withPosition(mechanismRotations));
    lastPositionTarget = meters;
    stopped = false;
  }

  @Override
  public void setStop() {
    // 停止输出同时中止当前的复位：下一次复位重新计时。
    reset.cancel();

    if (stopped) {
      return;
    }

    leader.setControl(stopRequest.withOutput(0));
    stopped = true;
    lastPositionTarget = Double.NaN;
  }

  @Override
  public void close() {
    leaderPower.close();
    followerPower.close();
    leader.close();
    follower.close();
  }
}
