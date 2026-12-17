// 定义原始里程计批次、设备状态和底盘输出的记录回放边界。
// 轮组顺序固定 FL、FR、BL、BR，时间戳统一使用 WPILib 秒。
package frc.robot.subsystems.drive;

import frc.robot.lib.hardware.ctre.TalonFXPower;
import java.util.OptionalDouble;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** 可记录的传感器批次边界。模块数组用 FL/FR/BL/BR，时间戳用 WPILib 秒。 */
public interface DriveIO extends AutoCloseable {
  @AutoLog
  class DriveIOInputs extends TalonFXPower.Inputs {
    // 供电数组顺序为前四行走、后四转向，组内为 FL/FR/BL/BR。
    public DriveIOInputs() {
      super(8);
    }

    public boolean connected;
    public boolean odometryValid;
    public boolean deviceReset;
    public String backend = "NoHardware";
    public double timestampSeconds;
    public double odometryPeriodSeconds;
    public double odometryFrequencyHz;
    public int successfulDaqs;
    public int failedDaqs;
    public Pose2d pose = Pose2d.ZERO;
    public Rotation2d rawHeading = Rotation2d.ZERO;
    public ChassisVelocities velocity = new ChassisVelocities();
    public SwerveModulePosition[] modulePositions = new SwerveModulePosition[0];
    public SwerveModuleVelocity[] moduleVelocities = new SwerveModuleVelocity[0];
    public SwerveModuleVelocity[] moduleTargets = new SwerveModuleVelocity[0];
    public double[] driveVolts = new double[4];
    public double[] steerVolts = new double[4];
    public double[] driveCurrentAmps = new double[4];
    public double[] steerCurrentAmps = new double[4];

    /** 低频缓存的温度（°C）与 CAN 占用率（0..1），独立于原始批次。 */
    public double[] driveTemperatureCelsius = new double[4];

    public double[] steerTemperatureCelsius = new double[4];
    public double canBusUtilization;
    public int canReceiveErrors;
    public int canTransmitErrors;
    public long canBusOffCount;
    public String canStatus = "Unavailable";
    public double[] sampleTimestamps = new double[0];
    public double[] sampleYawRadians = new double[0];

    /** 按样本展开的扁平数组，每个时间戳四个元素。 */
    public double[] sampleDistancesMeters = new double[0];

    public double[] sampleAnglesRadians = new double[0];
    public double[] sampleDriveRotorRotations = new double[0];
    public double[] sampleSteerRotations = new double[0];
    public double[] sampleSignalTimestamps = new double[0];

    /** 每样本四个驱动转子 + 四个转向 + 一个陀螺缓存时间戳，已转 WPILib 秒。 */
    public boolean[] sampleRawValid = new boolean[0];

    public double phoenixClockOffsetSeconds;
    public double nativeTimestampSeconds;
    public boolean[] sampleValid = new boolean[0];
    public int droppedSamples;
    public int malformedSamples;
    public double batteryVolts = 12;
  }

  default void setSupplyLimits(OptionalDouble drive, OptionalDouble steer) {}

  default void updateInputs(DriveIOInputs inputs) {}

  default void setVelocity(ChassisVelocities velocity) {}

  default void setModuleTargets(SwerveModuleVelocity[] targets, double[] forceX, double[] forceY) {}

  default void lockWheels() {}

  default void characterize(double volts, boolean steer) {}

  default void stop() {}

  default void resetPose(Pose2d pose) {}

  @Override
  default void close() {}
}
