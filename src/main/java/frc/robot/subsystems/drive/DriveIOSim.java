// SIM 底盘 IO：继承 DriveIOPhoenix，5 ms Notifier 推进官方 SimSwerveDrivetrain 并记录位姿快照。
// 后台只做厂商物理与快照，不做控制决策；关闭先停并 close Notifier 再 close native IO。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import com.ctre.phoenix6.swerve.SimSwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.generated.TunerConstants6766;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import java.util.Arrays;
import java.util.concurrent.atomic.AtomicReference;
import org.littletonrobotics.junction.Logger;
import org.wpilib.hardware.hal.SimBoolean;
import org.wpilib.hardware.hal.SimDevice;
import org.wpilib.hardware.hal.SimDevice.Direction;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

/**
 * 继承 {@link DriveIOPhoenix} 复用设备/请求/反馈，额外用 5 ms Notifier 推进官方模型并记录位姿快照。 模型初始摆放由构造参数在启动 Notifier
 * 前一次性写入；控制 {@code resetPose} 把模型一起摆到同一位姿。
 */
public final class DriveIOSim extends DriveIOPhoenix {
  // 只在桌面模型提供外部扰动。HAL 可以关闭某类 SimDevice，普通仿真仍应正常运行。
  private final SimDevice faults = SimDevice.create("6766:Drive");
  private final SimBoolean dropOdometry;
  private final SimBoolean inhibitModules;
  private boolean inhibited;
  private final DriveSimModel simModel;
  private final Notifier notifier;
  private double lastTickTime = Timer.getMonotonicTimestamp();
  private int placements;

  public DriveIOSim(DriveConfig config, Pose2d initialPose, TalonFXLimitWriter limitWriter) {
    this(
        config,
        initialPose,
        limitWriter,
        simulationModule(TunerConstants6766.FrontLeft),
        simulationModule(TunerConstants6766.FrontRight),
        simulationModule(TunerConstants6766.BackLeft),
        simulationModule(TunerConstants6766.BackRight));
  }

  private DriveIOSim(
      DriveConfig config,
      Pose2d initialPose,
      TalonFXLimitWriter limitWriter,
      SwerveModuleConstants<?, ?, ?>... modules) {
    super(limitWriter, config, TunerConstants6766.DrivetrainConstants, modules);
    if (faults != null) {
      dropOdometry = faults.createBoolean("DropOdometry", Direction.INPUT, false);
      inhibitModules = faults.createBoolean("InhibitModules", Direction.INPUT, false);
    } else {
      dropOdometry = null;
      inhibitModules = null;
    }
    simModel =
        new DriveSimModel(
            initialPose,
            config.drive().wheelRadiusMeters(),
            drivetrain.getPigeon2().getSimState(),
            modules);
    notifier = new Notifier(this::tick);
    notifier.setName("DriveSim");
    notifier.startPeriodic(0.005);
  }

  // 官方模型独立推进转向和驱动电机，补偿实车的机械耦合会让零轮速转舵产生运动。
  // Phoenix 的 with 方法就地写入，装配时还会改初始设备配置。每轮都从生成值派生私有副本。
  private static SwerveModuleConstants<?, ?, ?> simulationModule(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          module) {
    return new SwerveModuleConstants<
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
        .withCouplingGearRatio(0)
        .withWheelRadius(module.WheelRadius)
        .withSteerMotorGains(module.SteerMotorGains.clone())
        .withDriveMotorGains(module.DriveMotorGains.clone())
        .withSteerMotorClosedLoopOutput(module.SteerMotorClosedLoopOutput)
        .withDriveMotorClosedLoopOutput(module.DriveMotorClosedLoopOutput)
        .withSlipCurrent(module.SlipCurrent)
        .withSpeedAt12Volts(module.SpeedAt12Volts)
        .withDriveMotorType(module.DriveMotorType)
        .withSteerMotorType(module.SteerMotorType)
        .withFeedbackSource(module.FeedbackSource)
        .withDriveMotorInitialConfigs(module.DriveMotorInitialConfigs.clone())
        .withSteerMotorInitialConfigs(module.SteerMotorInitialConfigs.clone())
        .withEncoderInitialConfigs(module.EncoderInitialConfigs.clone())
        .withSteerInertia(module.SteerInertia)
        .withDriveInertia(module.DriveInertia)
        .withSteerFrictionVoltage(module.SteerFrictionVoltage)
        .withDriveFrictionVoltage(module.DriveFrictionVoltage);
  }

  private void tick() {
    double now = Timer.getMonotonicTimestamp();
    double dt = now - lastTickTime;
    lastTickTime = now;
    if (dt <= 0) {
      return;
    }
    simModel.tick(dt, RobotController.getBatteryVoltage(), drivetrain.getModules());
  }

  /** 当前模型位姿快照（只读）。供视觉 SystemSim.update 使用；resetPose 会把它摆到重置的位姿。 */
  public Pose2d modelPose() {
    return simModel.modelPose();
  }

  /** 当前模型底盘速度快照（只读）。 */
  public ChassisVelocities modelVelocity() {
    return simModel.modelVelocity();
  }

  // 重置位姿时把模型一起摆过去：相当于把车搬到该位姿，视觉观测才与估计一致。
  @Override
  public void resetPose(Pose2d pose) {
    simModel.placeAt(pose);
    placements++;
  }

  /** 模型被摆放的累计次数。仿真视觉据此丢弃按旧位置渲染、仍在延迟队列里的帧。 */
  public int placements() {
    return placements;
  }

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    super.updateInputs(inputs);
    // 只让本批不能参与积分，保留原始读数和时间戳供日志复盘。
    boolean drop = dropOdometry != null && dropOdometry.get();
    if (drop) Arrays.fill(inputs.sampleValid, false);
    inhibited = inhibitModules != null && inhibitModules.get();
    Logger.recordOutput("Simulation/DropOdometry", drop);
    Logger.recordOutput("Simulation/InhibitModules", inhibited);

    // 记录官方模型位姿/速度。
    Logger.recordOutput("Simulation/GroundTruth", simModel.modelPose());
    Logger.recordOutput("Simulation/TrueVelocity", simModel.modelVelocity());
  }

  @Override
  public void setModuleTargets(SwerveModuleVelocity[] targets, double[] x, double[] y) {
    // 控制层仍记录原请求，由厂商设备执行 Idle 并自然减速。未模拟碰撞或轮胎打滑。
    if (inhibited) {
      super.stop();
      return;
    }
    super.setModuleTargets(targets, x, y);
  }

  @Override
  public void close() {
    notifier.stop();
    notifier.close();
    if (faults != null) faults.close();
    super.close();
  }

  /**
   * 极薄官方 {@link SimSwerveDrivetrain} 子类：调用 final {@code update} 推进官方物理， 从 m_modules/m_kinem 用
   * WPILib SE(2) 几何记录模型位姿快照。不增加自建动力学。
   */
  static final class DriveSimModel extends SimSwerveDrivetrain {
    /** 模型位姿和模型航向一起发布，并发读写时拿到的总是完整的一组。 */
    private record ModelPose(Pose2d pose, Rotation2d heading) {}

    private final double wheelRadiusMeters;
    private final Pigeon2SimState pigeonSim;
    private volatile ChassisVelocities modelVelocity = new ChassisVelocities();

    // 模型航向与官方 m_lastAngle 分开保存：官方每个周期把 m_lastAngle 写进陀螺仪读数，摆放模型时只改模型
    // 航向，陀螺仪读数才不会跳变。模型航向沿用官方航向的增量，两者只在摆放之后相差一个常量。
    private final AtomicReference<ModelPose> model =
        new AtomicReference<>(new ModelPose(Pose2d.ZERO, Rotation2d.ZERO));

    // 上次快照时的官方航向，用来取官方航向的增量；只由 Notifier 线程读写。
    private Rotation2d lastOfficialHeading = Rotation2d.ZERO;

    DriveSimModel(
        Pose2d initialPose,
        double wheelRadiusMeters,
        Pigeon2SimState pigeonSim,
        SwerveModuleConstants<?, ?, ?>... moduleConstants) {
      super(extractLocations(moduleConstants), pigeonSim, moduleConstants);
      this.wheelRadiusMeters = wheelRadiusMeters;
      this.pigeonSim = pigeonSim;
      setInitialPose(initialPose);
    }

    private static Translation2d[] extractLocations(SwerveModuleConstants<?, ?, ?>[] modules) {
      var locations = new Translation2d[modules.length];
      for (int i = 0; i < modules.length; i++) {
        locations[i] = new Translation2d(modules[i].LocationX, modules[i].LocationY);
      }
      return locations;
    }

    void tick(double dtSeconds, double supplyVoltage, SwerveModule<?, ?, ?>... modules) {
      update(dtSeconds, supplyVoltage, modules);
      snapshotModelPose(dtSeconds);
    }

    // 用 WPILib SE(2) 几何记录位姿：机体速度 × dt 构成 Twist，航向增量取官方 m_lastAngle 本周期的增量。
    private void snapshotModelPose(double dt) {
      var states = new SwerveModuleVelocity[m_modules.length];
      for (int i = 0; i < m_modules.length; i++) {
        double wheelLinearVelocity =
            m_modules[i].DriveMotor.getAngularVelocity() * wheelRadiusMeters;
        double steerAngle = m_modules[i].SteerMotor.getAngularPosition();
        states[i] = new SwerveModuleVelocity(wheelLinearVelocity, new Rotation2d(steerAngle));
      }
      modelVelocity = m_kinem.toChassisVelocities(states);
      ModelPose current = model.get();
      Rotation2d heading = current.heading().plus(m_lastAngle.minus(lastOfficialHeading));
      lastOfficialHeading = m_lastAngle;
      double headingDelta = heading.minus(current.pose().getRotation()).getRadians();
      Twist2d twist = new Twist2d(modelVelocity.vx * dt, modelVelocity.vy * dt, headingDelta);
      // 快照计算期间发生摆放时放弃本次结果，下一周期从摆放后的状态继续。
      model.compareAndSet(current, new ModelPose(current.pose().transformBy(twist.exp()), heading));
    }

    Pose2d modelPose() {
      return model.get().pose();
    }

    ChassisVelocities modelVelocity() {
      return modelVelocity;
    }

    // 模型初始摆放：在 placeAt 之外再对齐官方 m_lastAngle 与官方 PigeonSimState raw yaw，保证首帧一致。
    void setInitialPose(Pose2d pose) {
      placeAt(pose);
      m_lastAngle = pose.getRotation();
      lastOfficialHeading = m_lastAngle;
      pigeonSim.setRawYaw(pose.getRotation().getDegrees());
    }

    // 运行中把模型摆到指定位姿。只改模型位姿和模型航向，不碰官方 m_lastAngle：
    // 估计器以重置前的陀螺仪读数为参考、按增量积分航向，读数跳变会被当成一次转向。
    void placeAt(Pose2d pose) {
      model.set(new ModelPose(pose, pose.getRotation()));
    }
  }
}
