// 电梯真实 IO：创建 leader 和 follower 两台 TalonFX，用 Motion Magic 做位置闭环。
// 米与机构转数的换算在 IO 边界完成；仿真 IO 继承这里，复用配置、请求和信号读取。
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
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;

/** 电梯 Phoenix IO：leader 带一台反向的 follower，位置闭环用 MotionMagicVoltage。 */
public class ElevatorIOPhoenix implements ElevatorIO {
  protected final TalonFX leader;
  protected final TalonFX follower;
  protected final ElevatorConfig config;

  // 请求实例复用：withX 修改自身，不每周期新建。团队默认 Pro 授权，FOC 显式开启。
  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut stopRequest = new VoltageOut(0).withEnableFOC(true);

  private final BaseStatusSignal positionSignal;
  private final BaseStatusSignal velocitySignal;
  private final BaseStatusSignal motorVoltageSignal;
  private final BaseStatusSignal statorCurrentSignal;
  // follower 跟随 leader 的输出，依赖 leader 的 MotorVoltage 持续发布；这里显式设频。
  private final BaseStatusSignal followerVoltageSignal;
  private final BaseStatusSignal followerCurrentSignal;

  // 装配是否成功：配置写入、follower 请求和信号设频都成功。
  private final boolean configured;

  // 去重：目标不变时不重复下发；stopped 表示当前是零输出。
  private double lastPositionTarget = Double.NaN;
  private boolean stopped = true;

  // 复位：朝底部限位开环输出，顶住后把底部记为行程下限。
  private final VoltageOut calibrationRequest = new VoltageOut(0).withEnableFOC(true);
  private final Debouncer stallDebouncer;
  private boolean initialized;
  private boolean resetTimedOut;
  // 正在复位：从开始到判定顶住或超时。
  private boolean resetting;
  private double resetStartedAtSec;
  // 已清零、读数还没变成新零点：setPosition 生效有延迟，读数确认后位置才可信。
  private boolean zeroRequested;

  public ElevatorIOPhoenix(ElevatorConfig config) {
    this.config = config;
    stallDebouncer =
        new Debouncer(config.calibrationDebounceSeconds(), Debouncer.DebounceType.BOTH);
    leader = new TalonFX(config.leaderMotorId(), new CANBus());
    follower = new TalonFX(config.followerMotorId(), new CANBus());
    StatusCode leaderConfigStatus = leader.getConfigurator().apply(configuration());
    StatusCode followerConfigStatus = follower.getConfigurator().apply(configuration());
    // follower 是常驻请求，只下发一次。
    StatusCode followerRequestStatus =
        follower.setControl(new Follower(leader.getDeviceID(), MotorAlignmentValue.Opposed));
    positionSignal = leader.getPosition();
    velocitySignal = leader.getVelocity();
    motorVoltageSignal = leader.getMotorVoltage();
    statorCurrentSignal = leader.getStatorCurrent();
    followerVoltageSignal = follower.getMotorVoltage();
    followerCurrentSignal = follower.getStatorCurrent();
    StatusCode frequencyStatus =
        BaseStatusSignal.setUpdateFrequencyForAll(
            50,
            positionSignal,
            velocitySignal,
            motorVoltageSignal,
            statorCurrentSignal,
            followerVoltageSignal,
            followerCurrentSignal);
    configured =
        leaderConfigStatus.isOK()
            && followerConfigStatus.isOK()
            && followerRequestStatus.isOK()
            && frequencyStatus.isOK();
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
            motorVoltageSignal,
            statorCurrentSignal,
            followerVoltageSignal,
            followerCurrentSignal);
    inputs.positionMeters = positionSignal.getValueAsDouble() * config.metersPerMechRotation();
    inputs.velocityMps = velocitySignal.getValueAsDouble() * config.metersPerMechRotation();
    inputs.appliedVolts = motorVoltageSignal.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrentSignal.getValueAsDouble();
    inputs.followerVolts = followerVoltageSignal.getValueAsDouble();
    inputs.followerStatorCurrentAmps = followerCurrentSignal.getValueAsDouble();
    // 清零请求生效后，读数与行程下限一致，位置才可信。
    boolean zeroConfirmed =
        zeroRequested
            && Math.abs(inputs.positionMeters - config.minMeters()) < config.toleranceMeters();
    if (zeroConfirmed) {
      zeroRequested = false;
      initialized = true;
    }
    inputs.initialized = initialized;
    inputs.resetTimedOut = resetTimedOut;
    inputs.connected = configured && refreshStatus.isOK();
  }

  /** 堵转复位：每个周期朝底部限位开环输出；电流和速度同时达到条件并持续一段时间，判定顶住。 */
  @Override
  public void reset() {
    if (initialized || resetTimedOut || zeroRequested) {
      return;
    }
    if (!resetting) {
      // 开始一次复位：记下开始时间，去抖器从零开始。
      resetting = true;
      resetStartedAtSec = Timer.getTimestamp();
      stallDebouncer.calculate(false);
    }
    leader.setControl(calibrationRequest.withOutput(config.calibrationVolts()));
    // 复位期间不是零输出：之后的停止要真正下发零电压。
    stopped = false;
    lastPositionTarget = Double.NaN;

    // 顶住限位：电流达到阈值，并且速度降到阈值以下，持续 calibrationDebounceSeconds。
    boolean overCurrent =
        Math.abs(statorCurrentSignal.getValueAsDouble())
            >= config.calibrationCurrentThresholdAmps();
    boolean stoppedMoving =
        Math.abs(velocitySignal.getValueAsDouble() * config.metersPerMechRotation())
            <= config.calibrationVelocityThresholdMps();
    boolean stalled = stallDebouncer.calculate(overCurrent && stoppedMoving);

    double resetElapsedSec = Timer.getTimestamp() - resetStartedAtSec;
    if (stalled) {
      // 把底部限位记为行程下限，并停止输出；读数确认是新零点后，updateInputs 才报告复位完成。
      leader.setPosition(config.minMeters() / config.metersPerMechRotation());
      leader.setControl(stopRequest.withOutput(0));
      stopped = true;
      zeroRequested = true;
      resetting = false;
    } else if (resetElapsedSec > config.calibrationTimeoutSeconds()) {
      // 超时后保持到停止输出为止：上层流程转入停止状态，下一次复位重新计时。
      resetTimedOut = true;
      resetting = false;
    }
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
    resetting = false;
    zeroRequested = false;
    resetTimedOut = false;
    if (stopped) {
      return;
    }
    leader.setControl(stopRequest.withOutput(0));
    stopped = true;
    lastPositionTarget = Double.NaN;
  }

  @Override
  public void close() {
    leader.close();
    follower.close();
  }
}
