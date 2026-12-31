// 封装真实 Phoenix 设备，读取状态并发布四轮目标。
// DAQ 回调批量读取原始信号缓存后入队，定位融合留给主线程。
// REAL/SIM 共用原生设备、请求和反馈，仿真轮组参数由 DriveIOSim 在构造时传入。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.Utils;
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
import org.wpilib.math.kinematics.ChassisVelocities;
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
  private final SwerveRequest.ApplyRobotVelocity velocityRequest =
      new SwerveRequest.ApplyRobotVelocity()
          .withDriveRequestType(SwerveModule.DriveRequestType.Velocity)
          .withSteerRequestType(SwerveModule.SteerRequestType.Position)
          .withDesaturateWheelVelocities(true);
  private final SwerveRequest.Idle idle = new SwerveRequest.Idle();
  private final CANBus canBus;
  private final TalonFXPower[] motors = new TalonFXPower[8];

  // 两个采样时机各持有自己的信号。轮组和航向属 DAQ，电气与闭环反馈属主循环。
  private final BaseStatusSignal[] raw = new BaseStatusSignal[9];
  private final List<BaseStatusSignal> motorSignals = new ArrayList<>();
  private final BaseStatusSignal[] feedback = new BaseStatusSignal[motors.length * 4];
  private final double[] feedbackHz = new double[feedback.length];
  private boolean resetFault;
  private boolean baseline;
  private int dropped;
  private double lastSlowRead = Double.NEGATIVE_INFINITY;

  DriveIOPhoenix(
      TalonFXLimitWriter limitWriter,
      DriveConfig config,
      SwerveDrivetrainConstants<?> constants,
      SwerveModuleConstants<?, ?, ?>... modules) {
    this.config = config;
    canBus = constants.Network;

    drivetrain =
        new TunerConstants6766.TunerSwerveDrivetrain(
            constants, config.hardware().odometryHz(), modules);

    // 日志时钟在同一控制周期内冻结。用单调时钟的前后两次读数估计 Phoenix 时钟偏移。
    double before = Timer.getMonotonicTimestamp();
    double phoenixNow = Utils.getCurrentTimeSeconds();
    clockOffset = (before + Timer.getMonotonicTimestamp()) / 2 - phoenixNow;

    try {
      configureSignals();
    } catch (RuntimeException failure) {
      drivetrain.close();
      throw failure;
    }

    for (var motor : motors) {
      motor.finishSetup(limitWriter);
    }

    drivetrain.registerTelemetry(this::captureSample);
  }

  private void configureSignals() {
    resetCheckers.add(drivetrain.getPigeon().getResetOccurredChecker());

    raw[8] = drivetrain.getPigeon().getYaw(false);

    for (int i = 0; i < 4; i++) {
      var m = drivetrain.getModule(i);
      resetCheckers.add(m.getEncoder().getResetOccurredChecker());
      bindMotor(i, m.getDriveMotor());
      bindMotor(i + 4, m.getSteerMotor());
      raw[2 * i] = m.getDriveMotor().getRotorPosition(false);
      raw[2 * i + 1] = m.getSteerMotor().getPosition(false);
    }

    BaseStatusSignal.setUpdateFrequencyForAll(config.hardware().odometryHz(), raw);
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
    double sampleTime = state.Timestamp + clockOffset;
    boolean valid = Double.isFinite(sampleTime) && Double.isFinite(state.RawHeading.getRadians());
    boolean rawValid = true;

    // 轮径标定额外需要同一时刻的九路原始信号，缺失时不连带否定轮组里程计。
    BaseStatusSignal.refreshAll(raw);

    for (int i = 0; i < raw.length; i++) {
      var signal = raw[i];
      times[i] = signal.getTimestamp().getTime() + clockOffset;
      rawValid &= signal.getStatus().isOK() && Math.abs(times[i] - sampleTime) <= .015;
    }

    for (int i = 0; i < 4; i++) {
      distances[i] = state.ModulePositions[i].distance;
      angles[i] = state.ModulePositions[i].angle.getRadians();
      drive[i] = raw[2 * i].getValueAsDouble();
      steer[i] = raw[2 * i + 1].getValueAsDouble();
      valid &= Double.isFinite(distances[i]) && Double.isFinite(angles[i]);
      rawValid &= Double.isFinite(drive[i]) && Double.isFinite(steer[i]);
    }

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
    }
  }

  private void readModuleStatus(DriveIOInputs in) {
    boolean connected = drivetrain.getPigeon().isConnected();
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
    in.feedbackFrequencyHz = feedbackHz;

    for (int i = 0; i < feedback.length; i++) {
      var signal = feedback[i];
      in.feedbackStatus[i] = signal.getStatus().getName();
      in.feedbackTimestampSeconds[i] = signal.getTimestamp().getTime() + clockOffset;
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
    in.timestampSeconds = state.Timestamp + clockOffset;
    in.pose = state.Pose;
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

    int sampleCount = batch.size();
    in.sampleTimestamps = new double[sampleCount];
    in.sampleYawRadians = new double[sampleCount];
    in.sampleValid = new boolean[sampleCount];
    in.sampleDistancesMeters = new double[sampleCount * 4];
    in.sampleAnglesRadians = new double[sampleCount * 4];
    in.sampleDriveRotorRotations = new double[sampleCount * 4];
    in.sampleSteerRotations = new double[sampleCount * 4];
    in.sampleSignalTimestamps = new double[sampleCount * 9];
    in.sampleRawValid = new boolean[sampleCount];

    for (int i = 0; i < sampleCount; i++) {
      var sample = batch.get(i);
      int moduleOffset = i * 4;
      in.sampleTimestamps[i] = sample.timestamp;
      in.sampleYawRadians[i] = sample.yaw;
      in.sampleValid[i] = sample.valid;
      in.sampleRawValid[i] = sample.rawValid;
      System.arraycopy(sample.distances, 0, in.sampleDistancesMeters, moduleOffset, 4);
      System.arraycopy(sample.angles, 0, in.sampleAnglesRadians, moduleOffset, 4);
      System.arraycopy(sample.driveRotor, 0, in.sampleDriveRotorRotations, moduleOffset, 4);
      System.arraycopy(sample.steerRotations, 0, in.sampleSteerRotations, moduleOffset, 4);
      System.arraycopy(sample.signalTimes, 0, in.sampleSignalTimestamps, i * 9, 9);
    }
  }

  @Override
  public void setVelocity(ChassisVelocities velocity) {
    drivetrain.setControl(velocityRequest.withVelocity(velocity));
  }

  @Override
  public void setModuleTargets(SwerveModuleVelocity[] targets, double[] forceX, double[] forceY) {
    drivetrain.setControl(
        new ModuleRequest(targets, forceX, forceY, config.hardware().proLicensed()));
  }

  @Override
  public void lockWheels() {
    var targets = new SwerveModuleVelocity[4];
    var moduleLocations = config.model().moduleTranslations();

    for (int i = 0; i < 4; i++) {
      targets[i] = new SwerveModuleVelocity(0, moduleLocations[i].getAngle().orElseThrow());
    }

    setModuleTargets(targets, new double[4], new double[4]);
  }

  @Override
  public void stop() {
    drivetrain.setControl(idle);
  }

  @Override
  public void characterize(double volts, boolean steer) {
    SwerveRequest request = new SwerveRequest.SysIdSwerveTranslation().withVoltage(volts);

    if (steer) {
      request = new SwerveRequest.SysIdSwerveSteerGains().withVoltage(volts);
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

    ModuleRequest(
        SwerveModuleVelocity[] targets, double[] forceX, double[] forceY, boolean proLicensed) {
      for (int i = 0; i < requests.length; i++) {
        var target = new SwerveModuleVelocity(targets[i].velocity, targets[i].angle);
        requests[i] =
            new SwerveModule.ModuleRequest()
                .withVelocity(target)
                .withWheelForceFeedforwardX(forceX[i])
                .withWheelForceFeedforwardY(forceY[i])
                .withDriveRequest(SwerveModule.DriveRequestType.Velocity)
                .withSteerRequest(SwerveModule.SteerRequestType.Position)
                // 100 Hz 目标可能在 250 Hz 上重复，不从 DAQ dt 推断转向速度。
                .withUpdatePeriod(0)
                .withEnableFOC(proLicensed);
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
