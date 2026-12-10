// 唯一底盘资源：连接原始 IO、位姿估计与轮组目标生成，是位姿的唯一来源。
// 读取输入后更新位姿估计；PathPlanner 统一负责最终约束与轮力。
package frc.robot.subsystems.drive;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.*;
import frc.robot.Constants;
import frc.robot.subsystems.vision.VisionObservation;
import java.util.Arrays;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/** 唯一底盘资源：读输入、维护位姿估计、发布轮组目标；命令只通过这里的入口请求运动和查询位姿。 */
public final class Drive implements Mechanism, AutoCloseable {
  // 反馈增益是示例值，需要在地毯上实测调参。
  public static final double TRANSLATION_KP = 5;
  public static final double HEADING_KP = 5;
  public static final double HEADING_ACCELERATION = 10;

  private final DriveIO io;
  private final DriveConfig config;
  private final DrivePoseEstimator poseEstimator;
  private final BooleanSupplier disabled;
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

  public Drive(DriveIO io) {
    this(io, DriveConfig.combatA(), RobotState::isDisabled, Timer::getTimestamp);
  }

  public Drive(DriveIO io, DriveConfig config, BooleanSupplier disabled, DoubleSupplier clock) {
    this.io = io;
    this.config = config;
    this.disabled = disabled;
    this.controlPeriod = Constants.LOOP_PERIOD_SECONDS;
    this.poseEstimator = new DrivePoseEstimator(config, clock, disabled);

    // generator 与物理导出共用模型，模块配置保持每台底盘独立。
    var model = config.drive();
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
    generator =
        new SwerveSetpointGenerator(
            new RobotConfig(
                model.massKg(), model.inertiaKgMetersSquared(), module, model.moduleTranslations()),
            model.maxSteerRate());
    kinematics = new SwerveDriveKinematics(model.moduleTranslations());
  }

  public void readInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive/State", inputs);
    // 先更新里程计；本周期随后的视觉融合要按曝光时刻取历史位姿。
    poseEstimator.update(inputs);
  }

  /** 每周期输入与位姿估计更新后调用：机器人禁用或位姿估计不可用时停止输出。 */
  public void stopIfUnhealthy() {
    boolean healthy = poseHealthy();
    fault.set(!healthy);
    if (disabled.getAsBoolean() || !healthy) {
      stop();
    }
    Logger.recordOutput("Drive/Healthy", healthy);
  }

  public void runVelocity(ChassisVelocities requested) {
    if (disabled.getAsBoolean() || !poseHealthy()) {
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

  public void stopWithX() {
    if (disabled.getAsBoolean() || !poseHealthy()) {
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

  public Pose2d getPose() {
    return poseEstimator.current().pose();
  }

  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  public ChassisVelocities getVelocity() {
    return poseEstimator.current().velocity();
  }

  /** 视觉合格帧由此融合进底盘位姿估计器，返回接受结果或拒绝原因。 */
  public String addVisionObservation(VisionObservation observation) {
    return poseEstimator.addVisionObservation(observation);
  }

  /** 曝光时刻的历史航向，供视觉的单标签辅助解算使用；超出历史范围时返回空。 */
  public Optional<Rotation2d> sampleHeading(double timestamp) {
    return poseEstimator.sampleHeading(timestamp);
  }

  /** 位姿估计可用：设备已连接，轮组采样新鲜且有效。 */
  public boolean poseHealthy() {
    return poseEstimator.healthy();
  }

  /** 位姿估计精确：可用，并且已经播种或半秒内融合过视觉。 */
  public boolean posePrecise() {
    return poseEstimator.precise();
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
  public DriveConfig.DriveModel driveModel() {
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
    Logger.recordOutput("SysId/RequestedVolts", volts);
    Logger.recordOutput("SysId/Steer", steer);
  }

  /** 最近的原始转数缓存；标定只在 IO 提供有效原始样本时可用。 */
  public double[] rawRotorPositions() {
    if (inputs.sampleDriveRotorRotations.length < 4 || !latestRawSampleValid()) {
      return new double[0];
    }
    return Arrays.copyOfRange(
        inputs.sampleDriveRotorRotations,
        inputs.sampleDriveRotorRotations.length - 4,
        inputs.sampleDriveRotorRotations.length);
  }

  public double[] rawSteerPositions() {
    if (inputs.sampleSteerRotations.length < 4 || !latestRawSampleValid()) {
      return new double[0];
    }
    return Arrays.copyOfRange(
        inputs.sampleSteerRotations,
        inputs.sampleSteerRotations.length - 4,
        inputs.sampleSteerRotations.length);
  }

  public Rotation2d rawHeading() {
    return inputs.rawHeading;
  }

  private boolean latestRawSampleValid() {
    int n = inputs.sampleRawValid.length;
    return n > 0 && inputs.sampleRawValid[n - 1];
  }

  /** 重置估计位姿，并把位姿交给 IO：仿真会把模型一起摆到该位姿，视觉观测才与估计一致。 */
  public void resetPose(Pose2d pose) {
    poseEstimator.reset(pose);
    io.resetPose(pose);
    reseed = true;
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
