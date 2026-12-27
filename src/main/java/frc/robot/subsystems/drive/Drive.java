// 唯一底盘资源：连接原始 IO、位姿估计与轮组目标生成。
// 读取输入后更新位姿估计，每周期由容器调用 publishState 发布给 PoseState；PathPlanner 统一负责最终约束与轮力。
package frc.robot.subsystems.drive;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.*;
import frc.robot.Constants;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import frc.robot.subsystems.drive.DriveConfig.DriveModel;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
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
import org.wpilib.util.Alert;

/** 唯一底盘资源：读输入、维护位姿估计、发布轮组目标；命令通过这里请求运动，位姿的读取由 PoseState 提供。 */
public final class Drive implements Mechanism, AutoCloseable {
  // 反馈增益是示例值，需要在地毯上实测调参。
  public static final double TRANSLATION_KP = 5;
  public static final double HEADING_KP = 5;
  public static final double HEADING_ACCELERATION = 10;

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
  private final DoubleSupplier clock;
  private final double controlPeriod;
  private final DriveIOInputsAutoLogged inputs = new DriveIOInputsAutoLogged();
  private final SwerveSetpointGenerator generator;
  private final SwerveDriveKinematics kinematics;
  private final Alert fault =
      new Alert(
          "Drive",
          "Drivetrain unavailable",
          "Check CAN, sample age, IMU and reset status. Outputs stopped.",
          Alert.Level.HIGH);
  private SwerveSetpoint previous;
  private boolean reseed = true;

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
    this.clock = clock;
    this.poseState = poseState;
    this.controlPeriod = Constants.LOOP_PERIOD_SECONDS;
    this.poseEstimator = new DrivePoseEstimator(config, clock, disabled);

    // generator 与物理导出共用模型，模块配置保持每台底盘独立。
    var model = config.drive();
    generator = new SwerveSetpointGenerator(robotConfig(model), model.maxSteerRate());
    kinematics = new SwerveDriveKinematics(model.moduleTranslations());
  }

  /** 轨迹时间参数化与轮组目标生成使用同一车模，轮力只由后者输出。 */
  public static RobotConfig robotConfig(DriveModel model) {
    var motor = MotorModels.create(model.motor());
    var module =
        new ModuleConfig(
            model.wheelRadiusMeters(),
            model.maxModuleVelocity(),
            model.friction(),
            motor,
            model.driveRatio(),
            model.slipCurrentAmps(),
            1);
    return new RobotConfig(
        model.massKg(), model.inertiaKgMetersSquared(), module, model.moduleTranslations());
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

    // 先更新里程计；本周期随后的视觉融合要按曝光时刻取历史位姿。
    poseEstimator.update(inputs);
  }

  /**
   * 每周期输入阶段末尾调用一次：本周期的里程计和视觉融合都已完成，向 PoseState 发布这一份状态。 读输入和融合视觉的过程中不发布，PoseState
   * 在一个周期里只更新一次；重置位姿发生在调度阶段，{@link #resetPose} 会立即再发布一次。
   */
  public void publishState() {
    var current = poseEstimator.current();
    poseState.accept(
        new DriveStateSnapshot(
            current.pose(),
            current.velocity(),
            current.timestamp(),
            poseEstimator.healthy(),
            poseEstimator.precise(),
            poseEstimator.odometryPose(),
            current.quality()));
  }

  /** 每周期输入与位姿估计更新后调用：机器人禁用或位姿估计不可用时停止输出。 */
  public void stopIfUnhealthy() {
    boolean healthy = poseHealthy();
    fault.set(!healthy);

    if (disabled.getAsBoolean() || !healthy) {
      stop();
    }
  }

  public void runVelocity(ChassisVelocities requested) {
    if (!canCommandModules()) {
      stop();
      return;
    }

    if (reseed) {
      seedGenerator();
    }

    // 驾驶请求先限制总平移与旋转，轮组可执行限制再交给 generator。
    double norm = Math.hypot(requested.vx, requested.vy);
    double scale = 1;

    if (norm > config.drive().maxVelocity()) {
      scale = config.drive().maxVelocity() / norm;
    }

    var limited =
        new ChassisVelocities(
            requested.vx * scale,
            requested.vy * scale,
            Math.clamp(requested.omega, -config.drive().maxOmega(), config.drive().maxOmega()));

    // generator 只离散化一次，输出的最终轮力直接发布给 IO。
    previous =
        generator.generateSetpoint(
            previous, limited, null, controlPeriod, Math.clamp(inputs.batteryVolts, 1, 12));
    io.setModuleTargets(
        previous.moduleStates(),
        previous.feedforwards().robotRelativeForcesXNewtons(),
        previous.feedforwards().robotRelativeForcesYNewtons());

    Logger.recordOutput("Drive/RequestedVelocity", requested);
    Logger.recordOutput("Drive/ExecutableVelocity", previous.robotRelativeSpeeds());
    Logger.recordOutput("Drive/ModuleTargets", previous.moduleStates());
    Logger.recordOutput(
        "Drive/ForceXNewtons", previous.feedforwards().robotRelativeForcesXNewtons());
    Logger.recordOutput(
        "Drive/ForceYNewtons", previous.feedforwards().robotRelativeForcesYNewtons());
    Logger.recordOutput("Drive/Request", "Velocity");
  }

  /** 用实测模块速度作种子，generator 从当前状态推算下一周期目标。 */
  private void seedGenerator() {
    var states = inputs.moduleVelocities;

    // 无硬件 IO 不提供模块速度，退回由当前估计速度解算。
    if (states.length == 0) {
      states = kinematics.toSwerveModuleVelocities(getVelocity());
    }

    previous = new SwerveSetpoint(getVelocity(), states, DriveFeedforwards.zeros(4));
    reseed = false;
  }

  /** 只有定角响应试验允许原地指定四轮角度。恢复驾驶前重新读取实测轮速。 */
  public void pointModules(Rotation2d angle) {
    if (!canCommandModules()) {
      stop();
      return;
    }

    var targets = new SwerveModuleVelocity[4];
    Arrays.setAll(targets, i -> new SwerveModuleVelocity(0, angle));
    var zero = new double[4];
    io.setModuleTargets(targets, zero, zero);
    reseed = true;
    Logger.recordOutput("Drive/ModuleTargets", targets);
    Logger.recordOutput("Drive/ForceXNewtons", zero);
    Logger.recordOutput("Drive/ForceYNewtons", zero);
    Logger.recordOutput("Drive/Request", "SteerResponse");
  }

  /** 静止转向时，模组优化允许轮子反向等效。误差按半圈取最短角。 */
  public boolean anglesSettled(Rotation2d target) {
    if (inputs.moduleVelocities.length != 4) {
      return false;
    }

    for (var wheel : inputs.moduleVelocities) {
      double error = Math.IEEEremainder(wheel.angle.minus(target).getRadians(), Math.PI);

      if (!(Math.abs(error) <= Math.toRadians(2) && Math.abs(wheel.velocity) < .1)) {
        return false;
      }
    }

    return true;
  }

  // 停车后尚未发过闭环目标，IO 没有模式计时。电流模式首拍也必须先确认反馈新鲜。
  private boolean canCommandModules() {
    if (disabled.getAsBoolean() || !poseHealthy()) {
      return false;
    }

    return !config.control().usesCurrent()
        || inputs.closedLoopReady(clock.getAsDouble(), config.control(), false);
  }

  public boolean closedLoopFeedbackReady(double now, boolean checkMode) {
    return !inputs.controlFault && inputs.closedLoopReady(now, config.control(), checkMode);
  }

  public void stopWithX() {
    if (!canCommandModules()) {
      stop();
      return;
    }

    io.lockWheels();
    reseed = true;
    Logger.recordOutput("Drive/Request", "Brake");
  }

  public void stop() {
    io.stop();
    reseed = true;
    Logger.recordOutput("Drive/Request", "Idle");
  }

  /** 估计器当前速度，只供底盘内部使用；对外读取走 PoseState。 */
  private ChassisVelocities getVelocity() {
    return poseEstimator.current().velocity();
  }

  /** 视觉合格帧由此融合进底盘位姿估计器，返回接受结果或拒绝原因。 */
  public String addVisionObservation(VisionObservation observation) {
    return poseEstimator.addVisionObservation(observation);
  }

  /** Vision 传入一组非空且曝光时间相同的观测。整组只判断一次许可，普通融合仍逐相机进行。 */
  public void addVisionObservation(List<VisionObservation> exposure) {
    poseEstimator.addVisionObservation(exposure);
  }

  /** 曝光时刻的历史航向，供视觉的单标签辅助解算使用；超出历史范围时返回空。 */
  public Optional<Rotation2d> sampleHeading(double timestamp) {
    return poseEstimator.sampleHeading(timestamp);
  }

  /** 位姿估计可用：设备已连接，轮组采样新鲜且有效。只供底盘内部判断是否放行。 */
  private boolean poseHealthy() {
    return poseEstimator.healthy() && !inputs.controlFault;
  }

  /** 尚未产生第一份目标时，可执行速度以零报告。 */
  public ChassisVelocities executableVelocity() {
    if (previous == null) {
      return new ChassisVelocities();
    }

    return previous.robotRelativeSpeeds();
  }

  public DriveConfig config() {
    return config;
  }

  /** 驱动模型：质量、几何、增益与限速；命令按此整形驾驶输入。 */
  public DriveModel driveModel() {
    return config.drive();
  }

  public double controlPeriod() {
    return controlPeriod;
  }

  public void characterize(double volts, boolean steer) {
    if (disabled.getAsBoolean() || !poseHealthy()) {
      stop();
      return;
    }

    reseed = true;
    io.characterize(Math.clamp(volts, -6, 6), steer);
    Logger.recordOutput("Drive/Request", "SysId");
    Logger.recordOutput("SysId/RequestedVolts", volts);
    Logger.recordOutput("SysId/Steer", steer);
  }

  /** 从同一条 DAQ 样本取四角和航向。数组为当前批次的副本，后续读数不覆盖标定起点。 */
  public record WheelSample(double time, Rotation2d yaw, double[] rotor, double[] steer) {}

  public Optional<WheelSample> wheelSample(double now) {
    int n = inputs.sampleTimestamps.length;

    if (n == 0
        || inputs.sampleRawValid.length != n
        || inputs.sampleValid.length != n
        || inputs.sampleYawRadians.length != n
        || inputs.sampleDriveRotorRotations.length != 4 * n
        || inputs.sampleSteerRotations.length != 4 * n
        || inputs.sampleSignalTimestamps.length != 9 * n
        || !inputs.sampleValid[n - 1]
        || !inputs.sampleRawValid[n - 1]) {
      return Optional.empty();
    }

    double time = inputs.sampleTimestamps[n - 1];
    double yaw = inputs.sampleYawRadians[n - 1];
    double age = now - time;

    if (!(age >= -.01 && age < .1) || !Double.isFinite(yaw)) {
      return Optional.empty();
    }
    if (!DriveIOInputs.rawSignalsAligned(inputs.sampleSignalTimestamps, 9 * (n - 1), time)) {
      return Optional.empty();
    }

    int first = 4 * (n - 1);

    for (int i = first; i < 4 * n; i++) {
      if (!Double.isFinite(inputs.sampleDriveRotorRotations[i])
          || !Double.isFinite(inputs.sampleSteerRotations[i])) {
        return Optional.empty();
      }
    }

    return Optional.of(
        new WheelSample(
            time,
            Rotation2d.fromRadians(yaw),
            Arrays.copyOfRange(inputs.sampleDriveRotorRotations, first, 4 * n),
            Arrays.copyOfRange(inputs.sampleSteerRotations, first, 4 * n)));
  }

  public Rotation2d rawHeading() {
    return inputs.rawHeading;
  }

  /** 重置估计并立即发布。原始传感器、在途图像和车身位置保持连续。 */
  public void resetPose(Pose2d pose) {
    poseEstimator.reset(pose);
    reseed = true;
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
