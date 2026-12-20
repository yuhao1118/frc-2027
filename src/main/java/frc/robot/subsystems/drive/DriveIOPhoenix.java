// 封装真实 Phoenix 设备，读取状态并发布四轮目标。
// DAQ 回调只复制缓存测量入队，定位融合留给主线程。
// REAL/SIM 共用原生设备、请求和反馈，仿真轮组参数由 DriveIOSim 在构造时传入。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.*;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.generated.TunerConstants6766;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.lib.hardware.ctre.TalonFXPower;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.OptionalDouble;
import java.util.function.BooleanSupplier;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

/** 唯一真实底盘 IO；按选中 profile 建立原生配置，回调只把缓存测量复制进有界队列。 */
public class DriveIOPhoenix implements DriveIO {
  private static final double PEAK_VOLTS = 12;

  private record Sample(
      double timestamp,
      double yaw,
      double[] distances,
      double[] angles,
      double[] driveRotor,
      double[] steerRotations,
      double[] signalTimes,
      boolean valid,
      boolean rawValid) {}

  protected final TunerConstants6766.TunerSwerveDrivetrain drivetrain;
  private final DriveConfig config;
  private final double clockOffset;
  private final ArrayDeque<Sample> samples = new ArrayDeque<>();
  private final List<BooleanSupplier> resetCheckers = new ArrayList<>();
  private final SwerveRequest.Idle idle = new SwerveRequest.Idle();
  private final CANBus canBus;
  private final TalonFXPower[] motors = new TalonFXPower[8];
  private final BaseStatusSignal[] electrical = new BaseStatusSignal[motors.length * 3];
  private boolean resetFault;
  private boolean baseline;
  private int dropped;
  private double lastSlowRead = Double.NEGATIVE_INFINITY;

  protected DriveIOPhoenix(
      TalonFXLimitWriter limitWriter,
      DriveConfig config,
      SwerveDrivetrainConstants constants,
      SwerveModuleConstants<?, ?, ?>... modules) {
    this.config = config;
    canBus = constants.Network;
    // 先完成原生 drivetrain 创建，再做时钟夹取。
    drivetrain =
        new TunerConstants6766.TunerSwerveDrivetrain(
            constants, config.drive().odometryHz(), modules);
    // 用单调时钟夹取 Phoenix 信号时钟偏移：Logger.start() 会把 Timer.getTimestamp 重定向到
    // 日志时钟，构造期间该时钟只在周期入口更新，夹取窗口会被冻结时间压扁。单调时钟不受影响。
    double before = Timer.getMonotonicTimestamp();
    double phoenixNow = Utils.getCurrentTimeSeconds();
    clockOffset = (before + Timer.getMonotonicTimestamp()) / 2 - phoenixNow;
    configureSignals();
    for (var motor : motors) motor.finishSetup(limitWriter);
    drivetrain.registerTelemetry(this::captureSample);
  }

  // Phoenix 装配时会修改参数。为两个队号和仿真分别复制配置，再设置远端反馈与电压上限。
  protected static SwerveModuleConstants<?, ?, ?> moduleCopy(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          module) {
    var copy =
        new SwerveModuleConstants<
                TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
            .withSteerMotorId(module.SteerMotorId)
            .withDriveMotorId(module.DriveMotorId)
            .withEncoderId(module.EncoderId)
            .withEncoderOffset(module.EncoderOffset)
            .withLocationX(module.LocationX)
            .withLocationY(module.LocationY)
            .withDriveMotorInverted(module.DriveMotorInverted)
            .withSteerMotorInverted(module.SteerMotorInverted)
            .withEncoderInverted(module.EncoderInverted)
            .withDriveMotorGearRatio(module.DriveMotorGearRatio)
            .withSteerMotorGearRatio(module.SteerMotorGearRatio)
            .withCouplingGearRatio(module.CouplingGearRatio)
            .withWheelRadius(module.WheelRadius)
            .withSteerMotorGains(module.SteerMotorGains.clone())
            .withDriveMotorGains(module.DriveMotorGains.clone())
            .withSteerMotorClosedLoopOutput(module.SteerMotorClosedLoopOutput)
            .withDriveMotorClosedLoopOutput(module.DriveMotorClosedLoopOutput)
            .withSlipCurrent(module.SlipCurrent)
            .withSpeedAt12Volts(module.SpeedAt12Volts)
            .withDriveMotorType(module.DriveMotorType)
            .withSteerMotorType(module.SteerMotorType)
            .withFeedbackSource(SteerFeedbackType.RemoteCANcoder)
            .withDriveMotorInitialConfigs(module.DriveMotorInitialConfigs.clone())
            .withSteerMotorInitialConfigs(module.SteerMotorInitialConfigs.clone())
            .withEncoderInitialConfigs(module.EncoderInitialConfigs.clone())
            .withSteerInertia(module.SteerInertia)
            .withDriveInertia(module.DriveInertia)
            .withSteerFrictionVoltage(module.SteerFrictionVoltage)
            .withDriveFrictionVoltage(module.DriveFrictionVoltage);
    copy.DriveMotorInitialConfigs.Voltage.withPeakForwardVoltage(PEAK_VOLTS)
        .withPeakReverseVoltage(-PEAK_VOLTS);
    copy.SteerMotorInitialConfigs.Voltage.withPeakForwardVoltage(PEAK_VOLTS)
        .withPeakReverseVoltage(-PEAK_VOLTS);
    return copy;
  }

  private void configureSignals() {
    resetCheckers.add(drivetrain.getPigeon2().getResetOccurredChecker());

    List<BaseStatusSignal> raw = new ArrayList<>();
    List<BaseStatusSignal> slow = new ArrayList<>();
    raw.add(drivetrain.getPigeon2().getYaw());
    for (int i = 0; i < 4; i++) {
      var m = drivetrain.getModule(i);
      resetCheckers.add(m.getEncoder().getResetOccurredChecker());
      bindMotor(i, m.getDriveMotor());
      bindMotor(i + 4, m.getSteerMotor());
      slow.add(m.getDriveMotor().getDeviceTemp());
      slow.add(m.getSteerMotor().getDeviceTemp());
      raw.add(m.getDriveMotor().getRotorPosition());
      raw.add(m.getSteerMotor().getPosition());
    }
    drivetrain.optimizeBusUtilization();
    BaseStatusSignal.setUpdateFrequencyForAll(5, slow.toArray(BaseStatusSignal[]::new));
    BaseStatusSignal.setUpdateFrequencyForAll(
        config.drive().odometryHz(), raw.toArray(BaseStatusSignal[]::new));
  }

  private void bindMotor(int index, TalonFX motor) {
    var signals = new TalonFXPower(motor);
    motors[index] = signals;
    electrical[3 * index] = signals.voltage;
    electrical[3 * index + 1] = signals.stator;
    electrical[3 * index + 2] = signals.supply;
    BaseStatusSignal.setUpdateFrequencyForAll(50, signals.voltage, signals.stator);
  }

  @Override
  public void setSupplyLimits(OptionalDouble drive, OptionalDouble steer) {
    for (int i = 0; i < 4; i++) {
      motors[i].setSupplyLimit(drive);
      motors[i + 4].setSupplyLimit(steer);
    }
  }

  private void captureSample(SwerveDriveState state) {
    double[] distances = new double[4];
    double[] angles = new double[4];
    double[] drive = new double[4];
    double[] steer = new double[4];
    double[] times = new double[9];
    boolean valid = Double.isFinite(state.RawHeading.getRadians());
    boolean rawValid = true;

    // 复制 Phoenix DAQ 测量入队，定位融合由主线程执行。
    for (int i = 0; i < 4; i++) {
      distances[i] = state.ModulePositions[i].distance;
      angles[i] = state.ModulePositions[i].angle.getRadians();
      var module = drivetrain.getModule(i);
      var rotor = module.getDriveMotor().getRotorPosition();
      var azimuth = module.getSteerMotor().getPosition();
      drive[i] = rotor.getValueAsDouble();
      steer[i] = azimuth.getValueAsDouble();
      times[i * 2] = rotor.getTimestamp().getTime() + clockOffset;
      times[i * 2 + 1] = azimuth.getTimestamp().getTime() + clockOffset;
      valid &= Double.isFinite(distances[i]) && Double.isFinite(angles[i]);
      rawValid &= rotor.getStatus().isOK() && azimuth.getStatus().isOK();
    }

    // 原始转数与 IMU 时间单独校验，不借用位置样本的有效标志。
    var yaw = drivetrain.getPigeon2().getYaw();
    times[8] = yaw.getTimestamp().getTime() + clockOffset;
    rawValid &= yaw.getStatus().isOK();
    for (double t : times) {
      rawValid &= Math.abs(t - (state.Timestamp + clockOffset)) <= .015;
    }

    var sample =
        new Sample(
            state.Timestamp + clockOffset,
            state.RawHeading.getRadians(),
            distances,
            angles,
            drive,
            steer,
            times,
            valid,
            rawValid);
    enqueue(sample);
  }

  private void enqueue(Sample sample) {
    synchronized (samples) {
      if (samples.size() == 256) {
        samples.removeFirst();
        dropped++;
      }
      samples.addLast(sample);
    }
  }

  @Override
  public void updateInputs(DriveIOInputs in) {
    var state = drivetrain.getStateCopy();
    double now = Timer.getTimestamp();
    readSlowStatus(in, now);
    readModuleStatus(in);
    copyState(in, state);
    copyBatch(in, drainSamples(in));
  }

  private void readSlowStatus(DriveIOInputs in, double now) {
    if (now - lastSlowRead >= .2) {
      lastSlowRead = now;
      var status = canBus.getStatus();
      in.canBusUtilization = status.BusUtilization;
      in.canReceiveErrors = status.REC;
      in.canTransmitErrors = status.TEC;
      in.canBusOffCount = status.BusOffCount;
      in.canStatus = status.Status.getName();
      for (int i = 0; i < 4; i++) {
        in.driveTemperatureCelsius[i] =
            drivetrain.getModule(i).getDriveMotor().getDeviceTemp(false).getValueAsDouble();
        in.steerTemperatureCelsius[i] =
            drivetrain.getModule(i).getSteerMotor().getDeviceTemp(false).getValueAsDouble();
      }
    }
  }

  private void readModuleStatus(DriveIOInputs in) {
    BaseStatusSignal.refreshAll(electrical);
    boolean connected = drivetrain.getPigeon2().isConnected();
    boolean reset = false;
    for (var checker : resetCheckers) {
      reset |= checker.getAsBoolean();
    }
    var modules = drivetrain.getModules();
    for (int i = 0; i < 4; i++) {
      var drive = motors[i];
      var steer = motors[i + 4];
      drive.readInputs(in, i);
      steer.readInputs(in, i + 4);
      connected &= drive.connected() && steer.connected() && modules[i].getEncoder().isConnected();
      reset |= drive.rebooted() || steer.rebooted();
      in.driveVolts[i] = drive.voltage.getValueAsDouble();
      in.steerVolts[i] = steer.voltage.getValueAsDouble();
      in.driveCurrentAmps[i] = drive.stator.getValueAsDouble();
      in.steerCurrentAmps[i] = steer.stator.getValueAsDouble();
    }
    // 设备重启在首次连上后才记录，避免启动瞬间的噪声误报。
    if (baseline) {
      resetFault |= reset;
    }
    baseline |= connected && drivetrain.isOdometryValid();
    in.connected = connected;
    in.deviceReset = resetFault;
    in.odometryValid = drivetrain.isOdometryValid();
  }

  private void copyState(DriveIOInputs in, SwerveDriveState state) {
    in.backend = "Phoenix";
    in.timestampSeconds = state.Timestamp + clockOffset;
    in.pose = state.Pose;
    in.nativeTimestampSeconds = state.Timestamp;
    in.phoenixClockOffsetSeconds = clockOffset;
    in.rawHeading = state.RawHeading;
    in.velocity = state.Velocity;
    in.modulePositions = state.ModulePositions;
    in.moduleVelocities = state.ModuleVelocities;
    in.moduleTargets = state.ModuleTargets;
    in.odometryFrequencyHz = drivetrain.getOdometryFrequency();
    in.odometryPeriodSeconds = state.OdometryPeriod;
    in.successfulDaqs = state.SuccessfulDaqs;
    in.failedDaqs = state.FailedDaqs;
    in.batteryVolts = RobotController.getBatteryVoltage();
  }

  private List<Sample> drainSamples(DriveIOInputs in) {
    List<Sample> batch;
    synchronized (samples) {
      batch = new ArrayList<>(samples);
      samples.clear();
      in.droppedSamples = dropped;
    }
    return batch;
  }

  private static void copyBatch(DriveIOInputs in, List<Sample> batch) {
    int n = batch.size();
    in.sampleTimestamps = new double[n];
    in.sampleYawRadians = new double[n];
    in.sampleValid = new boolean[n];
    in.sampleDistancesMeters = new double[n * 4];
    in.sampleAnglesRadians = new double[n * 4];
    in.sampleDriveRotorRotations = new double[n * 4];
    in.sampleSteerRotations = new double[n * 4];
    in.sampleSignalTimestamps = new double[n * 9];
    in.sampleRawValid = new boolean[n];
    for (int s = 0; s < n; s++) {
      var v = batch.get(s);
      in.sampleTimestamps[s] = v.timestamp;
      in.sampleYawRadians[s] = v.yaw;
      in.sampleValid[s] = v.valid;
      in.sampleRawValid[s] = v.rawValid;
      System.arraycopy(v.distances, 0, in.sampleDistancesMeters, s * 4, 4);
      System.arraycopy(v.angles, 0, in.sampleAnglesRadians, s * 4, 4);
      System.arraycopy(v.driveRotor, 0, in.sampleDriveRotorRotations, s * 4, 4);
      System.arraycopy(v.steerRotations, 0, in.sampleSteerRotations, s * 4, 4);
      System.arraycopy(v.signalTimes, 0, in.sampleSignalTimestamps, s * 9, 9);
    }
  }

  @Override
  public void setModuleTargets(SwerveModuleVelocity[] targets, double[] x, double[] y) {
    if (resetFault) {
      stop();
      return;
    }
    drivetrain.setControl(new ModuleRequest(targets, x, y, config.drive().proLicensed()));
  }

  @Override
  public void lockWheels() {
    var t = new SwerveModuleVelocity[4];
    var loc = config.drive().moduleTranslations();
    for (int i = 0; i < 4; i++) {
      t[i] = new SwerveModuleVelocity(0, loc[i].getAngle().orElseThrow());
    }
    setModuleTargets(t, new double[4], new double[4]);
  }

  @Override
  public void stop() {
    drivetrain.setControl(idle);
  }

  @Override
  public void characterize(double volts, boolean steer) {
    if (resetFault) {
      stop();
      return;
    }
    SwerveRequest request = new SwerveRequest.SysIdSwerveTranslation().withVolts(volts);
    if (steer) {
      request = new SwerveRequest.SysIdSwerveSteerGains().withVolts(volts);
    }
    drivetrain.setControl(request);
  }

  @Override
  public void close() {
    stop();
    for (var motor : motors) motor.close();
    drivetrain.close();
  }

  /** 把 generator 算好的四轮状态与轮力发布给 Phoenix DAQ；不再做第二次离散化。 */
  static final class ModuleRequest implements SwerveRequest {
    private final SwerveModuleVelocity[] targets;
    private final double[] x;
    private final double[] y;
    private final boolean pro;

    ModuleRequest(SwerveModuleVelocity[] targets, double[] x, double[] y, boolean pro) {
      this.targets = new SwerveModuleVelocity[4];
      for (int i = 0; i < 4; i++) {
        this.targets[i] = new SwerveModuleVelocity(targets[i].velocity, targets[i].angle);
      }
      this.x = x.clone();
      this.y = y.clone();
      this.pro = pro;
    }

    @Override
    public StatusCode apply(
        SwerveDrivetrain.SwerveControlParameters parameters, SwerveModule<?, ?, ?>... modules) {
      for (int i = 0; i < modules.length; i++) {
        modules[i].apply(
            new SwerveModule.ModuleRequest()
                .withVelocity(targets[i])
                .withWheelForceFeedforwardX(x[i])
                .withWheelForceFeedforwardY(y[i])
                .withDriveRequest(SwerveModule.DriveRequestType.Velocity)
                .withSteerRequest(SwerveModule.SteerRequestType.Position)
                // 100 Hz 目标可能在 250 Hz 上重复，不从 DAQ dt 推断转向速度。
                .withUpdatePeriod(0)
                .withEnableFOC(pro));
      }
      return StatusCode.OK;
    }
  }
}
