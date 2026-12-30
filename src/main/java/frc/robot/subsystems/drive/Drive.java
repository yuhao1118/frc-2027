// 唯一底盘资源：连接原始 IO、位姿估计与轮组目标生成。
// 读取输入后更新位姿估计，每周期由容器调用 publishState 发布给 PoseState；PathPlanner 统一负责最终约束与轮力。
package frc.robot.subsystems.drive;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.PathFollowerGains;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PathEvents;
import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.*;
import frc.robot.Constants;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import frc.robot.subsystems.drive.DriveConfig.DriveModel;
import frc.robot.subsystems.power.PowerManager.Load;
import frc.robot.subsystems.vision.VisionObservation;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Predicate;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;
import org.wpilib.math.system.DCMotor;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.util.Alert;

/** 唯一底盘资源：读输入、维护位姿估计、发布轮组目标；命令通过这里请求运动，位姿的读取由 PoseState 提供。 */
public final class Drive implements Mechanism, AutoCloseable {
  // 转弯时要同时改变轮速与舵角。仿真绕障用保守制动预算，实车待复核。手动驾驶不受影响。
  private static final double FOLLOWER_BRAKING_MPS2 = 4.0;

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
  private final SwerveSetpointGenerator generator;
  private final TunableDouble translationKp;
  private final TunableDouble headingKp;
  private final Alert fault =
      new Alert(
          "Drive",
          "Drivetrain unavailable",
          "Check CAN, sample age, IMU and reset status. Outputs stopped.",
          Alert.Level.HIGH);
  private SwerveSetpoint previous;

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

    // generator 与物理导出共用模型，模块配置保持每台底盘独立。
    var model = config.drive();
    robotConfig = robotConfig(model);
    generator = new SwerveSetpointGenerator(robotConfig, model.maxSteerRate());
    translationKp = Tunables.addDouble("Pathfinding/KpXy", 5);
    headingKp = Tunables.addDouble("Pathfinding/KpHeading", 5);
  }

  /** 跟随与轮组生成共用此车模。按 12 V 标定轮速反推新接口要求的摩擦电流。 */
  public static RobotConfig robotConfig(DriveModel model) {
    var motor = DCMotor.getKrakenX60Foc(1).withReduction(model.driveRatio());
    double wheelRate = model.maxModuleVelocity() / model.wheelRadiusMeters();
    double frictionCurrent =
        Math.clamp(motor.getCurrent(wheelRate, 12), 0, model.slipCurrentAmps());
    var module =
        new ModuleConfig(
            model.wheelRadiusMeters(),
            model.friction(),
            motor,
            model.slipCurrentAmps(),
            frictionCurrent);
    return new RobotConfig(
        model.massKg(), model.inertiaKgMetersSquared(), module, model.moduleTranslations());
  }

  public RobotConfig robotConfig() {
    return robotConfig;
  }

  /** 命令只在启动时取一次。调参输入由 AdvantageKit 原生 Tunable 后端记录和恢复。 */
  public Optional<PathFollowerGains> followerGains() {
    double xy = translationKp.get();
    double heading = headingKp.get();
    Logger.recordOutput("Pathfinding/KpXy", xy);
    Logger.recordOutput("Pathfinding/KpHeading", heading);
    if (!(xy > 0 && heading > 0 && Double.isFinite(xy) && Double.isFinite(heading))) {
      return Optional.empty();
    }
    return Optional.of(
        new PathFollowerGains(
            new PIDConstants(xy, 0, 0),
            PathFollowerGains.DEFAULT.crossTrack(),
            new PIDConstants(heading, 0, 0)));
  }

  /** 三种追点命令共用本车实测初态、制动能力和轮组参数。路径、条件与事件由调用者决定。 */
  public PathFollower newFollower(
      PathPlannerPath path,
      PathFollowerGains gains,
      Predicate<String> condition,
      PathEvents events) {
    return new PathFollower(
        path,
        poseState.getPose(),
        poseState.getVelocity(),
        condition,
        events,
        gains,
        Constants.LOOP_PERIOD_SECONDS,
        Math.min(FOLLOWER_BRAKING_MPS2, robotConfig.maxBrakingAcceleration()),
        robotConfig.moduleConfig,
        config.drive().maxSteerRate());
  }

  public PathFollower newFollower(PathPlannerPath path, PathFollowerGains gains) {
    return newFollower(path, gains, ignored -> false, new PathEvents(ignored -> {}));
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

    // 先更新里程计，让随后的视觉融合能按曝光时刻取历史位姿。
    poseEstimator.update(inputs);
  }

  /** 常规发布在视觉融合结束后。调度阶段发生的 resetPose 立即再发布。 */
  public void publishState() {
    poseState.accept(poseEstimator.current());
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

    // 停车、标定或重置后，从四轮实测值接续，不沿用上次目标。
    if (previous == null) {
      previous =
          new SwerveSetpoint(inputs.velocity, inputs.moduleVelocities, DriveFeedforwards.zeros(4));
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
            previous,
            limited,
            null,
            Constants.LOOP_PERIOD_SECONDS,
            Math.clamp(inputs.batteryVolts, 1, 12));
    var forceX = previous.feedforwards().robotRelativeForcesXNewtons();
    var forceY = previous.feedforwards().robotRelativeForcesYNewtons();
    io.setModuleTargets(previous.moduleStates(), forceX, forceY);

    Logger.recordOutput("Drive/RequestedVelocity", requested);
    Logger.recordOutput("Drive/ExecutableVelocity", previous.robotRelativeSpeeds());
    Logger.recordOutput("Drive/ModuleTargets", previous.moduleStates());
    Logger.recordOutput("Drive/ForceXNewtons", forceX);
    Logger.recordOutput("Drive/ForceYNewtons", forceY);
    Logger.recordOutput("Drive/Request", "Velocity");
  }

  /** 只有定角响应试验允许原地指定四轮角度。恢复驾驶前重新读取实测轮速。 */
  public void pointModules(Rotation2d angle) {
    if (stopIfUnavailable()) {
      return;
    }

    var targets = new SwerveModuleVelocity[4];
    Arrays.setAll(targets, i -> new SwerveModuleVelocity(0, angle));
    var zero = new double[4];
    io.setModuleTargets(targets, zero, zero);
    previous = null;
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
    previous = null;
    Logger.recordOutput("Drive/Request", "Brake");
  }

  public void stop() {
    io.stop();
    previous = null;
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

  /** 驱动模型：质量、几何、增益与限速；命令按此整形驾驶输入。 */
  public DriveModel driveModel() {
    return config.drive();
  }

  public void characterize(double volts, boolean steer) {
    if (stopIfUnavailable()) {
      return;
    }

    previous = null;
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
    previous = null;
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
    translationKp.close();
    headingKp.close();
    fault.close();
    io.close();
  }
}
