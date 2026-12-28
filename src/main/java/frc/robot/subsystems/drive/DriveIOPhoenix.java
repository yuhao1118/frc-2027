// 封装真实 Phoenix 设备，读取状态并发布四轮目标。
// DAQ 回调批量读取原始信号缓存后入队，定位融合留给主线程。
// REAL/SIM 共用原生设备、请求和反馈，仿真轮组参数由 DriveIOSim 在构造时传入。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.swerve.*;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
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

/** 唯一真实底盘 IO；按选中 profile 建立原生配置，回调把同批缓存测量复制进有界队列。 */
public class DriveIOPhoenix implements DriveIO {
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

  // 两个采样时机各持有自己的信号。轮组和航向属 DAQ，电气与闭环反馈属主循环。
  private final BaseStatusSignal[] raw = new BaseStatusSignal[9];
  private final List<BaseStatusSignal> motorSignals = new ArrayList<>();
  private final BaseStatusSignal[] feedback = new BaseStatusSignal[motors.length * 4];
  private final double[] feedbackHz = new double[feedback.length];
  private final String[] controllerSetup = new String[motors.length];
  private boolean setupVerified = true;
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

    try {
      configureSignals();
      readConfiguration(modules);
    } catch (RuntimeException failure) {
      drivetrain.close();
      throw failure;
    }

    for (var motor : motors) {
      motor.finishSetup(limitWriter);
    }

    drivetrain.registerTelemetry(this::captureSample);
  }

  // 只在启动时核对实际下发的电压增益。读回失败禁止响应试验，不阻塞正常驾驶。
  private void readConfiguration(SwerveModuleConstants<?, ?, ?>[] modules) {
    for (int i = 0; i < 4; i++) {
      var module = drivetrain.getModule(i);
      checkSlot(i, module.getDriveMotor(), modules[i].DriveMotorGains);
      checkSlot(i + 4, module.getSteerMotor(), modules[i].SteerMotorGains);
    }
  }

  private void checkSlot(int index, TalonFX motor, Slot0Configs requested) {
    var actual = new Slot0Configs();
    var configurator = motor.getConfigurator();
    var status = configurator.refresh(actual);

    if (status == StatusCode.RxTimeout) {
      status = configurator.refresh(actual);
    }

    var result = status.getName();

    if (status.isOK() && !matchesGains(requested, actual)) {
      result = "Slot0 与下发副本不符 " + actual;
      setupVerified = false;
    }

    setupVerified &= status.isOK();
    controllerSetup[index] = "ID=" + motor.getDeviceID() + " Voltage " + result;
  }

  // Phoenix 的静摩擦等增益按固件精度量化。比较读回，不把回读值重写为目标值。
  static boolean matchesGains(Slot0Configs requested, Slot0Configs actual) {
    return matches(actual.kP, requested.kP)
        && matches(actual.kI, requested.kI)
        && matches(actual.kD, requested.kD)
        && matches(actual.kS, requested.kS)
        && matches(actual.kV, requested.kV)
        && matches(actual.kA, requested.kA)
        && matches(actual.kG, requested.kG)
        && actual.StaticFeedforwardSign == requested.StaticFeedforwardSign;
  }

  private static boolean matches(double actual, double expected) {
    return Math.abs(actual - expected) <= .001;
  }

  private void configureSignals() {
    resetCheckers.add(drivetrain.getPigeon2().getResetOccurredChecker());

    List<BaseStatusSignal> slow = new ArrayList<>();
    raw[8] = drivetrain.getPigeon2().getYaw(false);

    for (int i = 0; i < 4; i++) {
      var m = drivetrain.getModule(i);
      resetCheckers.add(m.getEncoder().getResetOccurredChecker());
      bindMotor(i, m.getDriveMotor());
      bindMotor(i + 4, m.getSteerMotor());
      slow.add(m.getDriveMotor().getDeviceTemp());
      slow.add(m.getSteerMotor().getDeviceTemp());
      raw[2 * i] = m.getDriveMotor().getRotorPosition(false);
      raw[2 * i + 1] = m.getSteerMotor().getPosition(false);
    }

    BaseStatusSignal.setUpdateFrequencyForAll(5, slow.toArray(BaseStatusSignal[]::new));
    BaseStatusSignal.setUpdateFrequencyForAll(config.drive().odometryHz(), raw);
    motorSignals.addAll(List.of(feedback));
    drivetrain.optimizeBusUtilization();

    for (int i = 0; i < feedback.length; i++) {
      feedbackHz[i] = feedback[i].getAppliedUpdateFrequency();
    }
  }

  private void bindMotor(int index, TalonFX motor) {
    var signals = new TalonFXPower(motor);
    motors[index] = signals;
    motorSignals.add(signals.voltage);
    motorSignals.add(signals.stator);
    motorSignals.add(signals.supply);
    int offset = 4 * index;
    feedback[offset] = motor.getTorqueCurrent(false);
    feedback[offset + 1] = motor.getClosedLoopReference(false);
    feedback[offset + 2] = motor.getClosedLoopError(false);
    feedback[offset + 3] = motor.getControlMode(false);
    BaseStatusSignal.setUpdateFrequencyForAll(
        100, feedback[offset], feedback[offset + 1], feedback[offset + 2]);
    BaseStatusSignal.setUpdateFrequencyForAll(
        50, signals.voltage, signals.stator, feedback[offset + 3]);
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

    // 非阻塞批量读一次，避免在原生遥测锁内逐个 getter 刷新九次。逐项核对状态和时间。
    BaseStatusSignal.refreshAll(raw);

    for (int i = 0; i < 4; i++) {
      distances[i] = state.ModulePositions[i].distance;
      angles[i] = state.ModulePositions[i].angle.getRadians();
      var rotor = raw[2 * i];
      var azimuth = raw[2 * i + 1];
      drive[i] = rotor.getValueAsDouble();
      steer[i] = azimuth.getValueAsDouble();
      times[i * 2] = rotor.getTimestamp().getTime() + clockOffset;
      times[i * 2 + 1] = azimuth.getTimestamp().getTime() + clockOffset;
      valid &= Double.isFinite(distances[i]) && Double.isFinite(angles[i]);
      rawValid &= rotor.getStatus().isOK() && azimuth.getStatus().isOK();
    }

    // 原始转数与 IMU 时间单独校验，不借用位置样本的有效标志。
    var yaw = raw[8];
    times[8] = yaw.getTimestamp().getTime() + clockOffset;
    rawValid &= yaw.getStatus().isOK();
    double sampleTime = state.Timestamp + clockOffset;
    rawValid &= DriveIOInputs.rawSignalsAligned(times, 0, sampleTime);

    synchronized (samples) {
      if (samples.size() == 256) {
        samples.removeFirst();
        dropped++;
      }

      samples.addLast(
          new Sample(
              sampleTime,
              state.RawHeading.getRadians(),
              distances,
              angles,
              drive,
              steer,
              times,
              valid,
              rawValid));
    }
  }

  @Override
  public void updateInputs(DriveIOInputs in) {
    var state = drivetrain.getStateCopy();
    double now = Timer.getTimestamp();

    readSlowStatus(in, now);
    BaseStatusSignal.refreshAll(motorSignals);
    readModuleStatus(in);
    readFeedback(in);
    copyState(in, state);
    in.controllerSetup = controllerSetup;
    in.setupVerified = setupVerified;

    copyBatch(in);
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

    in.connected = connected;
    in.deviceReset = resetFault;
    in.odometryValid = drivetrain.isOdometryValid();
    baseline |= connected && in.odometryValid;
  }

  // 与电气组共用刚读到的缓存。信号缺失影响响应试验，不替代里程计健康。
  private void readFeedback(DriveIOInputs in) {
    for (int i = 0; i < feedback.length; i++) {
      var signal = feedback[i];
      in.feedbackStatus[i] = signal.getStatus().getName();
      in.feedbackTimestampSeconds[i] = signal.getTimestamp().getTime() + clockOffset;
      in.feedbackFrequencyHz[i] = feedbackHz[i];
    }

    for (int i = 0; i < motors.length; i++) {
      int offset = i * 4;
      in.torqueCurrentAmps[i] = feedback[offset].getValueAsDouble();
      in.closedLoopReference[i] = feedback[offset + 1].getValueAsDouble();
      in.closedLoopError[i] = feedback[offset + 2].getValueAsDouble();
      in.controlMode[i] =
          ControlModeValue.valueOf((int) feedback[offset + 3].getValueAsDouble()).name();
    }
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

  // 只在交换队列时持锁。摊平为日志数组不占用采样线程。
  private void copyBatch(DriveIOInputs in) {
    List<Sample> batch;

    synchronized (samples) {
      batch = new ArrayList<>(samples);
      samples.clear();
      in.droppedSamples = dropped;
    }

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

    for (var motor : motors) {
      motor.close();
    }

    drivetrain.close();
  }

  /** 把 generator 算好的四轮状态与轮力发布给 Phoenix DAQ；不再做第二次离散化。 */
  private static final class ModuleRequest implements SwerveRequest {
    private final SwerveModule.ModuleRequest[] requests = new SwerveModule.ModuleRequest[4];

    ModuleRequest(SwerveModuleVelocity[] targets, double[] x, double[] y, boolean pro) {
      for (int i = 0; i < requests.length; i++) {
        var target = new SwerveModuleVelocity(targets[i].velocity, targets[i].angle);
        requests[i] =
            new SwerveModule.ModuleRequest()
                .withVelocity(target)
                .withWheelForceFeedforwardX(x[i])
                .withWheelForceFeedforwardY(y[i])
                .withDriveRequest(SwerveModule.DriveRequestType.Velocity)
                .withSteerRequest(SwerveModule.SteerRequestType.Position)
                // 100 Hz 目标可能在 250 Hz 上重复，不从 DAQ dt 推断转向速度。
                .withUpdatePeriod(0)
                .withEnableFOC(pro);
      }
    }

    @Override
    public StatusCode apply(
        SwerveDrivetrain.SwerveControlParameters parameters, SwerveModule<?, ?, ?>... modules) {
      for (int i = 0; i < modules.length; i++) {
        modules[i].apply(requests[i]);
      }

      return StatusCode.OK;
    }
  }
}
