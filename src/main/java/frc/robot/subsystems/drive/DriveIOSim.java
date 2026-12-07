// SIM 底盘 IO：继承 DriveIOPhoenix，5 ms Notifier 推进官方 SimSwerveDrivetrain 并记录位姿快照。
// 后台只做厂商物理与快照，不做控制决策；关闭先停并 close Notifier 再 close native IO。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.sim.Pigeon2SimState;
import com.ctre.phoenix6.swerve.SimSwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.generated.TunerConstants6766;
import org.littletonrobotics.junction.Logger;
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
 * 前一次性写入；控制 {@code resetPose} 不移动模型参考。
 */
public final class DriveIOSim extends DriveIOPhoenix {
  private final DriveSimModel simModel;
  private final Notifier notifier;
  private double lastTickTime = Timer.getMonotonicTimestamp();

  public DriveIOSim() {
    this(DriveConfig.combatA(), Pose2d.ZERO);
  }

  public DriveIOSim(DriveConfig config) {
    this(config, Pose2d.ZERO);
  }

  public DriveIOSim(DriveConfig config, Pose2d initialPose) {
    super(
        config,
        TunerConstants6766.DrivetrainConstants,
        TunerConstants6766.FrontLeft,
        TunerConstants6766.FrontRight,
        TunerConstants6766.BackLeft,
        TunerConstants6766.BackRight);
    simModel =
        new DriveSimModel(
            initialPose,
            config.drive().wheelRadiusMeters(),
            drivetrain.getPigeon2().getSimState(),
            TunerConstants6766.FrontLeft,
            TunerConstants6766.FrontRight,
            TunerConstants6766.BackLeft,
            TunerConstants6766.BackRight);
    notifier = new Notifier(this::tick);
    notifier.setName("DriveSim");
    notifier.startPeriodic(0.005);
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

  /** 当前模型位姿快照（只读）。供视觉 SystemSim.update 使用；不受 resetPose 影响。 */
  public Pose2d modelPose() {
    return simModel.modelPose();
  }

  /** 当前模型底盘速度快照（只读）。 */
  public ChassisVelocities modelVelocity() {
    return simModel.modelVelocity();
  }

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    super.updateInputs(inputs);
    // 记录官方模型位姿/速度。
    Logger.recordOutput("Simulation/GroundTruth", simModel.modelPose());
    Logger.recordOutput("Simulation/TrueVelocity", simModel.modelVelocity());
  }

  @Override
  public void close() {
    notifier.stop();
    notifier.close();
    super.close();
  }

  /**
   * 极薄官方 {@link SimSwerveDrivetrain} 子类：调用 final {@code update} 推进官方物理， 从
   * m_modules/m_kinem/m_lastAngle 用 WPILib SE(2) 几何记录模型位姿快照。不增加自建动力学。
   */
  static final class DriveSimModel extends SimSwerveDrivetrain {
    private final double wheelRadiusMeters;
    private final Pigeon2SimState pigeonSim;
    private volatile Pose2d modelPose = Pose2d.ZERO;
    private volatile ChassisVelocities modelVelocity = new ChassisVelocities();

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

    // 用 WPILib SE(2) 几何记录位姿：机体速度 × dt 构成 Twist，航向增量取官方 m_lastAngle 与上次快照之差。
    private void snapshotModelPose(double dt) {
      var states = new SwerveModuleVelocity[m_modules.length];
      for (int i = 0; i < m_modules.length; i++) {
        double wheelLinearVelocity =
            m_modules[i].DriveMotor.getAngularVelocity() * wheelRadiusMeters;
        double steerAngle = m_modules[i].SteerMotor.getAngularPosition();
        states[i] = new SwerveModuleVelocity(wheelLinearVelocity, new Rotation2d(steerAngle));
      }
      modelVelocity = m_kinem.toChassisVelocities(states);
      double headingDelta = m_lastAngle.minus(modelPose.getRotation()).getRadians();
      Twist2d twist = new Twist2d(modelVelocity.vx * dt, modelVelocity.vy * dt, headingDelta);
      modelPose = modelPose.transformBy(twist.exp());
    }

    Pose2d modelPose() {
      return modelPose;
    }

    ChassisVelocities modelVelocity() {
      return modelVelocity;
    }

    // 模型初始摆放：同时设置 modelPose、m_lastAngle 与官方 PigeonSimState raw yaw，保证首帧一致。
    void setInitialPose(Pose2d pose) {
      modelPose = pose;
      m_lastAngle = pose.getRotation();
      pigeonSim.setRawYaw(pose.getRotation().getDegrees());
    }
  }
}
