// 定义原始里程计批次、设备状态和底盘输出的记录回放边界。
// 轮组顺序固定 FL、FR、BL、BR，时间戳统一使用 WPILib 秒。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import frc.robot.lib.hardware.ctre.TalonFXPower;
import frc.robot.subsystems.drive.DriveConfig.DriveControl;
import java.util.Arrays;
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
      Arrays.fill(controllerSetup, "Unknown");
      Arrays.fill(controlMode, "Unknown");
      Arrays.fill(feedbackStatus, "Missing");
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

    // 每个量均按行走四轮、转向四轮排列。闭环单位由实际模式决定，扭矩电流有正负。
    public double[] torqueCurrentAmps = new double[8];
    public double[] closedLoopReference = new double[8];
    public double[] closedLoopError = new double[8];
    public String[] controlMode = new String[8];
    public String[] controllerSetup = new String[8];
    public boolean setupVerified;
    public boolean controlFault;

    // 每台电机按扭矩电流、参考、误差、控制模式连续记录四项。时间戳用于检查各项新鲜度。
    public double[] feedbackTimestampSeconds = new double[32];
    public double[] feedbackFrequencyHz = new double[32];
    public String[] feedbackStatus = new String[32];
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

    /** 每个样本按四角依次记录转子、转向，最后是陀螺仪。时间戳已转 WPILib 秒。 */
    public double[] sampleSignalTimestamps = new double[0];

    /** 每个样本独立检查原始信号状态和对时。定位有效也可能缺标定读数。 */
    public boolean[] sampleRawValid = new boolean[0];

    public double phoenixClockOffsetSeconds;
    public double nativeTimestampSeconds;
    public boolean[] sampleValid = new boolean[0];
    public int droppedSamples;
    public int malformedSamples;
    public double batteryVolts = 12;

    // DAQ 记录一组九路，回放从展开的批次取同一组。两处都不能用错时样本标定。
    static boolean rawSignalsAligned(double[] times, int first, double sampleTime) {
      for (int i = first; i < first + 9; i++) {
        if (!(Math.abs(times[i] - sampleTime) <= .015)) {
          return false;
        }
      }

      return true;
    }

    /** 控制帧允许稍后到达，设备配置、数组形状和信号时效从第一拍就要有效。 */
    boolean closedLoopReady(double now, DriveControl control, boolean checkMode) {
      if (!setupVerified || !feedbackValid(now)) {
        return false;
      }

      return !checkMode || matchesClosedLoopModes(control);
    }

    /** 只看日志中的实际模式，电压允许设备按许可使用或回退 FOC，电流不允许回退。 */
    private boolean matchesClosedLoopModes(DriveControl control) {
      for (int i = 0; i < 4; i++) {
        String drive = controlMode[i];
        String steer = controlMode[i + 4];

        if (control.drive() == ClosedLoopOutputType.TorqueCurrentFOC) {
          if (!"VelocityTorqueCurrentFOC".equals(drive)) {
            return false;
          }
        } else if (!"VelocityVoltage".equals(drive) && !"VelocityVoltageFOC".equals(drive)) {
          return false;
        }

        if (control.steer() == ClosedLoopOutputType.TorqueCurrentFOC) {
          if (!"PositionTorqueCurrentFOC".equals(steer)) {
            return false;
          }
        } else if (!"PositionVoltage".equals(steer) && !"PositionVoltageFOC".equals(steer)) {
          return false;
        }
      }

      return true;
    }

    /** 调校与电流闭环要求八个设备都能给出信号，缺测时拒绝运行。 */
    public boolean feedbackValid(double now) {
      if (moduleVelocities.length != 4
          || feedbackStatus.length != 32
          || feedbackTimestampSeconds.length != 32
          || feedbackFrequencyHz.length != 32
          || controlMode.length != 8
          || closedLoopReference.length != 8
          || closedLoopError.length != 8
          || torqueCurrentAmps.length != 8) {
        return false;
      }

      for (var wheel : moduleVelocities) {
        if (!Double.isFinite(wheel.velocity) || !Double.isFinite(wheel.angle.getRadians())) {
          return false;
        }
      }

      for (int i = 0; i < 32; i++) {
        double age = now - feedbackTimestampSeconds[i];
        double hz = 100;

        if (i % 4 == 3) {
          hz = 50;
        }

        if (!"OK".equals(feedbackStatus[i])
            || !(feedbackFrequencyHz[i] >= hz)
            || !(age >= -.02 && age <= .06)) {
          return false;
        }
      }

      for (int i = 0; i < 8; i++) {
        if (!Double.isFinite(torqueCurrentAmps[i])
            || !Double.isFinite(closedLoopReference[i])
            || !Double.isFinite(closedLoopError[i])) {
          return false;
        }
      }

      return true;
    }
  }

  default void setSupplyLimits(OptionalDouble drive, OptionalDouble steer) {}

  default void updateInputs(DriveIOInputs inputs) {}

  default void setVelocity(ChassisVelocities velocity) {}

  default void setModuleTargets(SwerveModuleVelocity[] targets, double[] forceX, double[] forceY) {}

  default void lockWheels() {}

  default void characterize(double volts, boolean steer) {}

  default void stop() {}

  @Override
  default void close() {}
}
