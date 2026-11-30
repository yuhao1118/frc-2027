// 封装真实 Phoenix 设备，读取状态并发布四轮目标。
// DAQ 回调只复制缓存测量入队，定位融合留给主线程。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.swerve.*;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.*;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.config.RobotProfile;
import frc.robot.generated.TunerConstants;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

/** 唯一真实底盘 IO；按选中 profile 建立原生配置，回调只把缓存测量复制进有界队列。 */
public final class DriveIOPhoenix implements DriveIO {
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

  private final TunerConstants.TunerSwerveDrivetrain drivetrain;
  private final RobotProfile profile;
  private final double clockOffset;
  private final ArrayDeque<Sample> samples = new ArrayDeque<>();
  private final List<BooleanSupplier> resetCheckers = new ArrayList<>();
  private final SwerveRequest.Idle idle = new SwerveRequest.Idle();
  private final CANBus canBus;
  private boolean resetFault;
  private boolean baseline;
  private int dropped;
  private double lastSlowRead = Double.NEGATIVE_INFINITY;

  public DriveIOPhoenix(RobotProfile profile) {
    this.profile = profile;
    canBus = new CANBus(profile.drive().canBus());
    // 估算 Phoenix 时钟到 WPILib 时钟的偏移，把原生时间戳换算成控制时钟。
    double before = Timer.getTimestamp();
    double phoenixNow = Utils.getCurrentTimeSeconds();
    clockOffset = (before + Timer.getTimestamp()) / 2 - phoenixNow;
    drivetrain = createDrivetrain(profile);
    configureSignals();
    drivetrain.registerTelemetry(this::captureSample);
  }

  /** 用选中 profile 构造独立的原生底盘；不修改共享生成常量。 */
  static TunerConstants.TunerSwerveDrivetrain createDrivetrain(RobotProfile p) {
    var d = p.drive();
    var pigeon = new Pigeon2Configuration();
    pigeon.MountPose.MountPoseYaw = d.pigeonYawDegrees();
    pigeon.MountPose.MountPosePitch = d.pigeonPitchDegrees();
    pigeon.MountPose.MountPoseRoll = d.pigeonRollDegrees();

    var factory = moduleFactory(d);
    var modules = new SwerveModuleConstants<?, ?, ?>[4];
    var locations = d.moduleTranslations();
    for (int i = 0; i < 4; i++) {
      var m = p.modules().get(i);
      modules[i] =
          factory.createModuleConstants(
              m.steerId(),
              m.driveId(),
              m.encoderId(),
              m.offsetRotations(),
              locations[i].getX(),
              locations[i].getY(),
              m.driveInverted(),
              m.steerInverted(),
              m.encoderInverted());
    }
    return new TunerConstants.TunerSwerveDrivetrain(
        new SwerveDrivetrainConstants()
            .withNetwork(new CANBus(d.canBus()))
            .withPigeon2Id(d.pigeonId())
            .withPigeon2Configs(pigeon),
        d.odometryHz(),
        modules);
  }

  private static SwerveModuleConstantsFactory<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      moduleFactory(RobotProfile.DriveModel model) {
    // 电流保护与反馈类型在配置时一次确定，不改动共享生成配置。
    var drive = new TalonFXConfiguration();
    drive.CurrentLimits.SupplyCurrentLimit = 40;
    drive.CurrentLimits.SupplyCurrentLimitEnable = true;
    var steer = new TalonFXConfiguration();
    steer.CurrentLimits.StatorCurrentLimit = 40;
    steer.CurrentLimits.StatorCurrentLimitEnable = true;
    steer.CurrentLimits.SupplyCurrentLimit = 20;
    steer.CurrentLimits.SupplyCurrentLimitEnable = true;

    SteerFeedbackType feedback = SteerFeedbackType.RemoteCANcoder;
    if (model.proLicensed()) {
      feedback = SteerFeedbackType.FusedCANcoder;
    }

    return new SwerveModuleConstantsFactory<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
        .withDriveMotorGearRatio(model.driveRatio())
        .withSteerMotorGearRatio(model.steerRatio())
        .withCouplingGearRatio(model.couplingRatio())
        .withWheelRadius(model.wheelRadiusMeters())
        .withDriveMotorGains(
            new Slot0Configs()
                .withKP(model.driveKP())
                .withKS(model.driveKS())
                .withKV(model.driveKV())
                .withKA(0))
        .withSteerMotorGains(
            new Slot0Configs()
                .withKP(model.steerKP())
                .withKD(model.steerKD())
                .withKS(.1)
                .withKV(1.59))
        .withDriveMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
        .withSteerMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
        .withDriveMotorType(DriveMotorArrangement.TalonFX_Integrated)
        .withSteerMotorType(SteerMotorArrangement.TalonFX_Integrated)
        .withFeedbackSource(feedback)
        .withSlipCurrent(model.slipCurrentAmps())
        .withSpeedAt12Volts(model.maxModuleVelocity())
        .withDriveMotorInitialConfigs(drive)
        .withSteerMotorInitialConfigs(steer)
        .withEncoderInitialConfigs(new CANcoderConfiguration())
        .withSteerInertia(.01)
        .withDriveInertia(.035)
        .withSteerFrictionVoltage(.2)
        .withDriveFrictionVoltage(.2);
  }

  private void configureSignals() {
    resetCheckers.add(drivetrain.getPigeon2().getResetOccurredChecker());
    List<BaseStatusSignal> electrical = new ArrayList<>();
    List<BaseStatusSignal> raw = new ArrayList<>();
    List<BaseStatusSignal> slow = new ArrayList<>();
    raw.add(drivetrain.getPigeon2().getYaw());
    for (var m : drivetrain.getModules()) {
      resetCheckers.add(m.getDriveMotor().getResetOccurredChecker());
      resetCheckers.add(m.getSteerMotor().getResetOccurredChecker());
      resetCheckers.add(m.getEncoder().getResetOccurredChecker());
      electrical.add(m.getDriveMotor().getMotorVoltage());
      electrical.add(m.getSteerMotor().getMotorVoltage());
      electrical.add(m.getDriveMotor().getStatorCurrent());
      electrical.add(m.getSteerMotor().getStatorCurrent());
      slow.add(m.getDriveMotor().getDeviceTemp());
      slow.add(m.getSteerMotor().getDeviceTemp());
      raw.add(m.getDriveMotor().getRotorPosition());
      raw.add(m.getSteerMotor().getPosition());
    }
    BaseStatusSignal.setUpdateFrequencyForAll(50, electrical.toArray(BaseStatusSignal[]::new));
    drivetrain.optimizeBusUtilization();
    BaseStatusSignal.setUpdateFrequencyForAll(5, slow.toArray(BaseStatusSignal[]::new));
    BaseStatusSignal.setUpdateFrequencyForAll(
        profile.drive().odometryHz(), raw.toArray(BaseStatusSignal[]::new));
  }

  private void captureSample(SwerveDriveState state) {
    double[] distances = new double[4];
    double[] angles = new double[4];
    double[] drive = new double[4];
    double[] steer = new double[4];
    double[] times = new double[9];
    boolean valid = Double.isFinite(state.RawHeading.getRadians());
    boolean rawValid = true;

    // DAQ 只复制已缓存的信号，不在回调刷新硬件或运行定位融合。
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
    boolean connected = drivetrain.getPigeon2().isConnected();
    boolean reset = false;
    for (var checker : resetCheckers) {
      reset |= checker.getAsBoolean();
    }
    var modules = drivetrain.getModules();
    for (int i = 0; i < 4; i++) {
      var m = modules[i];
      connected &=
          m.getDriveMotor().isConnected()
              && m.getSteerMotor().isConnected()
              && m.getEncoder().isConnected();
      in.driveVolts[i] = m.getDriveMotor().getMotorVoltage().getValueAsDouble();
      in.steerVolts[i] = m.getSteerMotor().getMotorVoltage().getValueAsDouble();
      in.driveCurrentAmps[i] = m.getDriveMotor().getStatorCurrent().getValueAsDouble();
      in.steerCurrentAmps[i] = m.getSteerMotor().getStatorCurrent().getValueAsDouble();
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
    drivetrain.setControl(new ModuleRequest(targets, x, y, profile.drive().proLicensed()));
  }

  @Override
  public void lockWheels() {
    var t = new SwerveModuleVelocity[4];
    var loc = profile.drive().moduleTranslations();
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
