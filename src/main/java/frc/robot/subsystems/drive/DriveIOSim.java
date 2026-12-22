// SIM 底盘 IO：继承 DriveIOPhoenix，5 ms Notifier 独占推进选中的物理模型并回填设备。
// 后台只做物理与快照，不做控制决策；关闭先停并 close Notifier 再 close native IO。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import com.ctre.phoenix6.swerve.SimSwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.generated.TunerConstants6766;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import java.util.concurrent.atomic.AtomicReference;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

public final class DriveIOSim extends DriveIOPhoenix {
  /** 每次装配只建一个模型。主线程只能取快照，不能向后台写控制结果。 */
  public interface Model {
    void tick(double dtSeconds, double supplyVoltage, SwerveModule<?, ?, ?>... modules);

    Pose2d modelPose();

    default Pose3d modelPose3d() {
      return new Pose3d(modelPose());
    }

    ChassisVelocities modelVelocity();

    default void capture() {}

    default boolean placeAt(Pose2d pose) {
      return false;
    }
  }

  @FunctionalInterface
  public interface Factory {
    Model create(
        Pigeon2SimState pigeon,
        SwerveModuleConstants<?, ?, ?>[] constants,
        SwerveModule<?, ?, ?>[] devices);
  }

  private final Model simModel;
  private final Notifier notifier;
  private double lastTickTime;
  private int placements;

  public DriveIOSim(DriveConfig config, Pose2d initialPose, TalonFXLimitWriter limitWriter) {
    this(config, initialPose, limitWriter, null);
  }

  public DriveIOSim(
      DriveConfig config, Pose2d initialPose, TalonFXLimitWriter limitWriter, Factory factory) {
    this(
        config,
        initialPose,
        limitWriter,
        factory,
        simulationModule(TunerConstants6766.FrontLeft),
        simulationModule(TunerConstants6766.FrontRight),
        simulationModule(TunerConstants6766.BackLeft),
        simulationModule(TunerConstants6766.BackRight));
  }

  private DriveIOSim(
      DriveConfig config,
      Pose2d initialPose,
      TalonFXLimitWriter limitWriter,
      Factory factory,
      SwerveModuleConstants<?, ?, ?>... modules) {
    super(limitWriter, config, TunerConstants6766.DrivetrainConstants, modules);
    try {
      var pigeon = drivetrain.getPigeon2().getSimState();
      if (factory == null) {
        simModel =
            new DriveSimModel(initialPose, config.drive().wheelRadiusMeters(), pigeon, modules);
      } else {
        simModel = factory.create(pigeon, modules, drivetrain.getModules());
      }
      notifier = new Notifier(this::tick);
      notifier.setName("DriveSim");
      lastTickTime = Timer.getMonotonicTimestamp();
      notifier.startPeriodic(0.005);
    } catch (RuntimeException | Error failure) {
      super.close();
      throw failure;
    }
  }

  // 两条路径均独立推进转向和驱动电机，补偿实车的机械耦合会让零轮速转舵产生运动。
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

  /** 车模与模拟相机读取同一个机身原点。官方平面模型保持零高度。 */
  public Pose3d modelPose3d() {
    return simModel.modelPose3d();
  }

  public Pose2d modelPose() {
    return simModel.modelPose();
  }

  /** 当前模型底盘速度快照（只读）。 */
  public ChassisVelocities modelVelocity() {
    return simModel.modelVelocity();
  }

  // 官方对照可以重摆，桌面训练只重置估计，保留车身位置和在途图像。
  @Override
  public void resetPose(Pose2d pose) {
    if (simModel.placeAt(pose)) placements++;
  }

  /** 模型被摆放的累计次数。仿真视觉据此丢弃按旧位置渲染、仍在延迟队列里的帧。 */
  public int placements() {
    return placements;
  }

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    super.updateInputs(inputs);
    simModel.capture();
    Logger.recordOutput("Simulation/Placements", placements);
    var truth = simModel.modelPose3d();
    Logger.recordOutput("Simulation/GroundTruth", truth.toPose2d());
    Logger.recordOutput("Simulation/GroundTruth3d", truth);
    Logger.recordOutput("Simulation/TrueVelocity", simModel.modelVelocity());
  }

  @Override
  public void close() {
    notifier.stop();
    notifier.close();
    super.close();
  }

  /**
   * 极薄官方 {@link SimSwerveDrivetrain} 子类：调用 final {@code update} 推进官方物理， 从 m_modules/m_kinem 用
   * WPILib SE(2) 几何记录模型位姿快照。不增加自建动力学。
   */
  static final class DriveSimModel extends SimSwerveDrivetrain implements Model {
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

    @Override
    public void tick(double dtSeconds, double supplyVoltage, SwerveModule<?, ?, ?>... modules) {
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

    @Override
    public Pose2d modelPose() {
      return model.get().pose();
    }

    @Override
    public ChassisVelocities modelVelocity() {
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
    @Override
    public boolean placeAt(Pose2d pose) {
      model.set(new ModelPose(pose, pose.getRotation()));
      return true;
    }
  }
}
