// 作为唯一底盘资源，连接原始 IO、定位查询与轮组目标生成。
// 输入和融合在调度前执行，PathPlanner 统一负责最终约束与轮力。
package frc.robot.subsystems.drive;

import choreo.trajectory.SwerveSample;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.*;
import frc.robot.Constants;
import frc.robot.config.MotorModels;
import frc.robot.config.RobotProfile;
import frc.robot.config.robots.Profiles;
import frc.robot.localization.Localization;
import frc.robot.localization.VisionObservation;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/** 唯一底盘资源：读输入、查定位、发布轮组目标；命令只通过这里的入口请求运动。 */
public final class Drive extends SubsystemBase implements AutoCloseable {
  // 反馈增益是示例值，需要在地毯上实测调参。
  public static final double TRANSLATION_KP = 5;
  public static final double HEADING_KP = 5;
  public static final double HEADING_ACCELERATION = 10;

  private final DriveIO io;
  private final RobotProfile profile;
  private final Localization localization;
  private final BooleanSupplier disabled;
  private final double controlPeriod;
  private final DriveIOInputsAutoLogged inputs = new DriveIOInputsAutoLogged();
  private final SwerveSetpointGenerator generator;
  private final SwerveDriveKinematics kinematics;
  private final ArrayList<VisionObservation> pendingVision = new ArrayList<>();
  private final Alert fault =
      new Alert(
          "Drive",
          "Drivetrain unavailable",
          "Check CAN, sample age, IMU and reset status. Outputs stopped.",
          Alert.Level.HIGH);
  private SwerveSetpoint previous;
  private boolean reseed = true;

  public Drive(DriveIO io) {
    this(io, Profiles.primary(), Timer::getTimestamp, RobotState::isDisabled);
  }

  public Drive(DriveIO io, RobotProfile profile, DoubleSupplier clock, BooleanSupplier disabled) {
    this(
        io,
        profile,
        clock,
        disabled,
        Constants.LOOP_PERIOD_SECONDS,
        Localization.FusionParameters.defaults());
  }

  public Drive(
      DriveIO io,
      RobotProfile profile,
      DoubleSupplier clock,
      BooleanSupplier disabled,
      double controlPeriod,
      Localization.FusionParameters fusion) {
    this.io = io;
    this.profile = profile;
    this.disabled = disabled;
    this.controlPeriod = controlPeriod;
    localization = new Localization(profile, clock, fusion);

    // generator 与物理导出共用模型，模块配置保持每台底盘独立。
    var model = profile.drive();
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
  }

  public void updateLocalization() {
    localization.update(inputs);

    // 视觉按曝光时刻排序后逐帧融合，顺序与里程计批次无关。
    pendingVision.sort(
        Comparator.comparingDouble(VisionObservation::timestampSeconds)
            .thenComparing(VisionObservation::source));
    for (var observation : pendingVision) {
      localization.observe(observation, disabled.getAsBoolean());
    }
    pendingVision.clear();
    fault.set(!localization.healthy());
    if (disabled.getAsBoolean() || !localization.healthy()) {
      stop();
    }
    Logger.recordOutput("Drive/Pose", getPose());
    Logger.recordOutput("Drive/Healthy", localization.healthy());
  }

  public void runVelocity(ChassisVelocities requested) {
    if (disabled.getAsBoolean() || !localization.healthy()) {
      stop();
      return;
    }
    if (reseed) {
      seedGenerator();
    }

    // 驾驶请求先限制总平移与旋转，轮组可执行限制再交给 generator。
    double norm = Math.hypot(requested.vx, requested.vy);
    double scale = 1;
    if (norm > profile.drive().maxVelocity()) {
      scale = profile.drive().maxVelocity() / norm;
    }
    var limited =
        new ChassisVelocities(
            requested.vx * scale,
            requested.vy * scale,
            Math.clamp(requested.omega, -profile.drive().maxOmega(), profile.drive().maxOmega()));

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

  /** Choreo 轨迹前馈加场地坐标反馈；最终轮力由 generator 统一计算。 */
  public void followTrajectory(SwerveSample sample) {
    var pose = getPose();
    double xError = sample.x - pose.getX();
    double yError = sample.y - pose.getY();
    double headingError = sample.getPose().getRotation().minus(pose.getRotation()).getRadians();
    var feedback =
        new ChassisVelocities(
            TRANSLATION_KP * xError, TRANSLATION_KP * yError, HEADING_KP * headingError);
    runVelocity(
        new ChassisVelocities(
                sample.vx + feedback.vx, sample.vy + feedback.vy, sample.omega + feedback.omega)
            .toRobotRelative(pose.getRotation()));
    Logger.recordOutput("Auto/TargetPose", sample.getPose());
    Logger.recordOutput("Auto/TargetVelocity", sample.getChassisSpeeds());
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
    if (disabled.getAsBoolean() || !localization.healthy()) {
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
    return localization.current().pose();
  }

  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  public ChassisVelocities getVelocity() {
    return localization.current().velocity();
  }

  /** 尚未产生第一份目标时，可执行速度以零报告。 */
  public ChassisVelocities executableVelocity() {
    if (previous == null) {
      return new ChassisVelocities();
    }
    return previous.robotRelativeSpeeds();
  }

  public Localization localization() {
    return localization;
  }

  public RobotProfile profile() {
    return profile;
  }

  public double controlPeriod() {
    return controlPeriod;
  }

  public void characterize(double volts, boolean steer) {
    if (disabled.getAsBoolean() || !localization.healthy()) {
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

  public void resetPose(Pose2d pose) {
    localization.reset(pose);
    pendingVision.clear();
    reseed = true;
    Logger.recordOutput("Drive/PoseReset", pose);
  }

  public Optional<Pose2d> samplePose(double timestamp) {
    return localization.samplePose(timestamp);
  }

  public void queueVisionObservation(VisionObservation observation) {
    pendingVision.add(observation);
  }

  @Override
  public void close() {
    stop();
    CommandScheduler.getInstance().unregisterSubsystem(this);
    fault.close();
    io.close();
  }
}
