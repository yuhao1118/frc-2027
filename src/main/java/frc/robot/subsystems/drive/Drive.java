// 唯一底盘资源，融合位姿并检查输出许可。
// 车体速度由 Phoenix 解算，已经生成的四轮目标和轮力直接交给 IO。
package frc.robot.subsystems.drive;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import frc.robot.Constants;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import frc.robot.subsystems.drive.DriveConfig.DriveLimits;
import frc.robot.subsystems.drive.DriveConfig.DriveModel;
import frc.robot.subsystems.power.PowerManager.Load;
import frc.robot.subsystems.vision.VisionObservation;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.SystemcoreSim;
import org.wpilib.util.Alert;

/** 唯一底盘资源：读输入、维护位姿估计、发布轮组目标；命令通过这里请求运动，位姿的读取由 PoseState 提供。 */
public final class Drive implements Mechanism, AutoCloseable {
  // 与 DriveIOInputs 供电数组同序，先行走再转向。
  private static final List<String> MOTOR_NAMES =
      List.of(
          "FL_DRIVE",
          "FR_DRIVE",
          "BL_DRIVE",
          "BR_DRIVE",
          "FL_STEER",
          "FR_STEER",
          "BL_STEER",
          "BR_STEER");

  private final DriveIO io;
  private final DriveConfig config;
  private final DrivePoseEstimator poseEstimator;
  private final PoseState poseState;
  private final PowerState powerState;

  private final BooleanSupplier disabled;
  private final DriveIOInputsAutoLogged inputs = new DriveIOInputsAutoLogged();
  private final RobotConfig robotConfig;
  private final Alert fault =
      new Alert(
          "Drive",
          "Drivetrain unavailable",
          "Check CAN, sample age, IMU and reset status. Outputs stopped.",
          Alert.Level.HIGH);

  public Drive(
      DriveIO io,
      DriveConfig config,
      BooleanSupplier disabled,
      DoubleSupplier clock,
      PoseState poseState) {
    this(io, config, disabled, clock, poseState, new PowerState());
  }

  public Drive(
      DriveIO io,
      DriveConfig config,
      BooleanSupplier disabled,
      DoubleSupplier clock,
      PoseState poseState,
      PowerState powerState) {
    this.powerState = powerState;
    this.io = io;
    this.config = config;
    this.disabled = disabled;
    this.poseState = poseState;
    this.poseEstimator = new DrivePoseEstimator(config, clock, disabled);

    // 跟随与轮组生成共用此车模。按 12 V 标定轮速反推摩擦电流。
    var model = config.model();
    var calibration = model.module();
    var motor = DCMotor.getKrakenX60Foc(1).withReduction(calibration.driveRatio());
    double wheelRadiansPerSecond = calibration.speedAt12Volts() / calibration.wheelRadiusMeters();
    double frictionCurrentAmps =
        Math.clamp(motor.getCurrent(wheelRadiansPerSecond, 12), 0, calibration.slipCurrentAmps());
    var module =
        new ModuleConfig(
            calibration.wheelRadiusMeters(),
            model.friction(),
            motor,
            calibration.slipCurrentAmps(),
            frictionCurrentAmps);
    robotConfig =
        new RobotConfig(
            model.massKg(), model.inertiaKgMetersSquared(), module, model.moduleTranslations());
  }

  public RobotConfig getRobotConfig() {
    return robotConfig;
  }

  public List<String> limitReadIssues() {
    return inputs.limitReadIssues("DRIVE", MOTOR_NAMES);
  }

  /** 只汇总已由 Logger 恢复的本周期输入。 */
  public Load powerUsage() {
    var drive = Load.from(inputs.supplyCurrentAmps, inputs.supplyValid, 0, 4);
    var steer = Load.from(inputs.supplyCurrentAmps, inputs.supplyValid, 4, 4);

    Logger.recordOutput("Drive/Power/DriveAmps", drive.amps());
    Logger.recordOutput("Drive/Power/SteerAmps", steer.amps());
    return drive.plus(steer);
  }

  /** 运动请求仍由命令下发，空闲和禁用时也需要同步设备配置。 */
  public void writeOutputs() {
    var profile = powerState.getProfile();
    var drive = config.driveLimit(profile);
    var steer = config.steerLimit(profile);

    Logger.recordOutput("Drive/Power/DriveCapAmps", drive.orElse(0));
    Logger.recordOutput("Drive/Power/SteerCapAmps", steer.orElse(0));
    io.setSupplyLimits(drive, steer);
  }

  public void readInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive/State", inputs);
    // 原生 Motion 从 HAL 取电压。只在桌面回放还原记录值，不改变实车或物理仿真。
    if (Constants.MODE == Constants.Mode.REPLAY) {
      SystemcoreSim.setVInVoltage(inputs.batteryVolts);
    }

    // 先更新里程计，让随后的视觉融合能按曝光时刻取历史位姿。
    poseEstimator.update(inputs);
  }

  /** 常规发布在视觉融合结束后。调度阶段发生的 resetPose 立即再发布。 */
  public void publishState() {
    poseState.accept(poseEstimator.current(), poseEstimator::samplePose);
  }

  /** 输入和位姿更新后，若机器人停用或位姿不可信，立即停车。 */
  public void stopIfUnhealthy() {
    fault.set(!poseEstimator.healthy());
    stopIfUnavailable();
  }

  // 调度器可能在本拍停车后再次调用输出。设备断连、复位或里程计超时都必须保持停车。
  private boolean stopIfUnavailable() {
    if (disabled.getAsBoolean() || !poseEstimator.healthy()) {
      stop();
      return true;
    }

    return false;
  }

  public static boolean finite(ChassisVelocities speed) {
    return Double.isFinite(Math.hypot(speed.vx, speed.vy)) && Double.isFinite(speed.omega);
  }

  public void runVelocity(ChassisVelocities requested) {
    if (stopIfUnavailable()) {
      return;
    }

    double translationSpeed = Math.hypot(requested.vx, requested.vy);
    double translationScale = 1;

    double maxVelocity = limits().maxVelocity();
    if (translationSpeed > maxVelocity) {
      translationScale = maxVelocity / translationSpeed;
    }

    double maxOmega = limits().maxOmega();
    double limitedOmega = Math.clamp(requested.omega, -maxOmega, maxOmega);
    var limited =
        new ChassisVelocities(
            requested.vx * translationScale, requested.vy * translationScale, limitedOmega);

    var commanded = limited.discretize(Constants.LOOP_PERIOD_SECONDS);
    io.setVelocity(commanded);
    Logger.recordOutput("Drive/RequestedVelocity", requested);
    Logger.recordOutput("Drive/CommandedVelocity", commanded);
    Logger.recordOutput("Drive/Request", "Velocity");
  }

  /** 原生运动用当前拍的实测轮速和角度起步。 */
  public SwerveModuleVelocity[] moduleVelocities() {
    return inputs.moduleVelocities;
  }

  /** 已经离散化的轮组指令不能再经一次车体运动学。 */
  public void runSetpoint(SwerveSetpoint setpoint) {
    if (stopIfUnavailable()) {
      return;
    }
    var velocity = setpoint.robotRelativeSpeeds();
    if (!poseState.precise() || !finite(velocity)) {
      stop();
      return;
    }
    var forceX = setpoint.feedforwards().robotRelativeForcesXNewtons();
    var forceY = setpoint.feedforwards().robotRelativeForcesYNewtons();
    io.setModuleTargets(setpoint.moduleStates(), forceX, forceY);
    Logger.recordOutput("Drive/CommandedVelocity", velocity);
    Logger.recordOutput("Drive/ModuleTargets", setpoint.moduleStates());
    Logger.recordOutput("Drive/ForceXNewtons", forceX);
    Logger.recordOutput("Drive/ForceYNewtons", forceY);
    Logger.recordOutput("Drive/Request", "Setpoint");
  }

  /** 只有定角响应试验允许原地指定四轮角度。 */
  public void pointModules(Rotation2d angle) {
    if (stopIfUnavailable()) {
      return;
    }

    var targets = new SwerveModuleVelocity[4];
    Arrays.setAll(targets, i -> new SwerveModuleVelocity(0, angle));
    var zero = new double[4];
    io.setModuleTargets(targets, zero, zero);
    Logger.recordOutput("Drive/ModuleTargets", targets);
    Logger.recordOutput("Drive/ForceXNewtons", zero);
    Logger.recordOutput("Drive/ForceYNewtons", zero);
    Logger.recordOutput("Drive/Request", "SteerResponse");
  }

  /** 静止转向时，模组优化允许轮子反向等效。误差按半圈取最短角。 */
  public boolean anglesSettled(Rotation2d target) {
    for (var wheel : inputs.moduleVelocities) {
      double error = Math.IEEEremainder(wheel.angle.minus(target).getRadians(), Math.PI);

      if (!(Math.abs(error) <= Math.toRadians(2) && Math.abs(wheel.velocity) < .1)) {
        return false;
      }
    }

    return true;
  }

  public boolean feedbackRatesReady() {
    return inputs.feedbackRatesReady();
  }

  public boolean closedLoopFeedbackReady(double now, boolean checkMode) {
    return inputs.closedLoopReady(now, checkMode);
  }

  private void stopWithX() {
    if (stopIfUnavailable()) {
      return;
    }

    io.lockWheels();
    Logger.recordOutput("Drive/Request", "Brake");
  }

  public void stop() {
    io.stop();
    Logger.recordOutput("Drive/Request", "Idle");
  }

  /** Vision 传入一组非空且曝光时间相同的观测。整组只判断一次许可，普通融合仍逐相机进行。 */
  public void addVisionObservation(List<VisionObservation> exposure) {
    poseEstimator.addVisionObservation(exposure);
  }

  /** 曝光时刻的历史航向，供视觉的单标签辅助解算使用；超出历史范围时返回空。 */
  public Optional<Rotation2d> sampleHeading(double timestamp) {
    return poseEstimator.samplePose(timestamp).map(Pose2d::getRotation);
  }

  public DriveLimits limits() {
    return config.limits();
  }

  /** 轮径标定需要轮位和传动参数。 */
  public DriveModel driveModel() {
    return config.model();
  }

  public void characterize(double volts, boolean steer) {
    if (stopIfUnavailable()) {
      return;
    }

    io.characterize(Math.clamp(volts, -6, 6), steer);
    Logger.recordOutput("Drive/Request", "SysId");
    Logger.recordOutput("SysId/RequestedVolts", volts);
    Logger.recordOutput("SysId/Steer", steer);
  }

  /** 从同一条 DAQ 样本取四角和航向。数组为当前批次的副本，后续读数不覆盖标定起点。 */
  public record WheelSample(double time, Rotation2d yaw, double[] rotor, double[] steer) {}

  public Optional<WheelSample> wheelSample(double now) {
    int last = inputs.sampleTimestamps.length - 1;

    if (last < 0 || !inputs.sampleValid[last] || !inputs.sampleRawValid[last]) {
      return Optional.empty();
    }

    double time = inputs.sampleTimestamps[last];
    double age = now - time;

    if (!(age >= -.01 && age < .1)) {
      return Optional.empty();
    }

    int first = 4 * last;
    return Optional.of(
        new WheelSample(
            time,
            Rotation2d.fromRadians(inputs.sampleYawRadians[last]),
            Arrays.copyOfRange(inputs.sampleDriveRotorRotations, first, first + 4),
            Arrays.copyOfRange(inputs.sampleSteerRotations, first, first + 4)));
  }

  public Rotation2d rawHeading() {
    return inputs.rawHeading;
  }

  /** 重置估计并立即发布。原始传感器、在途图像和车身位置保持连续。 */
  public void resetPose(Pose2d pose) {
    poseEstimator.reset(pose);
    publishState();
    Logger.recordOutput("Drive/PoseReset", pose);
  }

  /** 持有期间把四轮摆成 X 形锁定；退出时恢复普通停止。 */
  public Command lockWheels() {
    return runRepeatedly(this::stopWithX).whenExited(this::stop).named("LockWheels");
  }

  @Override
  public void close() {
    stop();
    fault.close();
    io.close();
  }
}
