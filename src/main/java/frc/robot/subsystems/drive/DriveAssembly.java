// 按运行模式选择底盘 IO；底盘自己持有位姿估计器，并把估计状态发布给 PoseState。
// 实车代号直接创建真实硬件。SIM 只创建共享设备。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import frc.robot.Constants.Mode;
import frc.robot.generated.TunerConstants12429;
import frc.robot.generated.TunerConstants6766;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import frc.robot.subsystems.drive.DriveConfig.CurrentGains;
import frc.robot.subsystems.drive.DriveConfig.DriveControl;
import java.util.function.DoubleSupplier;
import org.wpilib.driverstation.RobotState;

/** 底盘装配：模式决定 IO，位姿估计器随 Drive 创建，估计状态发布到传入的 PoseState。 */
public final class DriveAssembly {
  public record Built(Drive drive, DriveIO io) {}

  private DriveAssembly() {}

  public static Built create(
      Mode mode,
      DriveConfig config,
      DoubleSupplier clock,
      PoseState poseState,
      PowerState powerState,
      TalonFXLimitWriter limitWriter) {
    DriveIO io =
        switch (mode) {
          case SIM -> new DriveIOSim(config, limitWriter);
          case REPLAY -> new DriveIO() {};
          case COMBAT_A -> new DriveIOCombatA(config, limitWriter);
          case COMBAT_B -> new DriveIOCombatB(config, limitWriter);
        };
    var drive = new Drive(io, config, RobotState::isDisabled, clock, poseState, powerState);
    return new Built(drive, io);
  }

  static SwerveModuleConstants<?, ?, ?>[] modules(Mode mode, DriveConfig config) {
    if (mode == Mode.REPLAY) throw new IllegalArgumentException("回放不装配设备");
    var control = config.control();
    config.checkOutputs(mode);
    if (mode == Mode.COMBAT_B) {
      if (!config.id().equals(DriveConfig.combatB().id()))
        throw new IllegalArgumentException("COMBAT_B 标定不匹配");
      return new SwerveModuleConstants<?, ?, ?>[] {
        module(mode, control, TunerConstants12429.FrontLeft),
        module(mode, control, TunerConstants12429.FrontRight),
        module(mode, control, TunerConstants12429.BackLeft),
        module(mode, control, TunerConstants12429.BackRight)
      };
    }
    if (!config.id().equals(DriveConfig.combatA().id()))
      throw new IllegalArgumentException("COMBAT_A 标定不匹配");
    return new SwerveModuleConstants<?, ?, ?>[] {
      module(mode, control, TunerConstants6766.FrontLeft),
      module(mode, control, TunerConstants6766.FrontRight),
      module(mode, control, TunerConstants6766.BackLeft),
      module(mode, control, TunerConstants6766.BackRight)
    };
  }

  // 模型独立积分舵轴和行走轴，再补偿机械耦合会让原地转舵产生虚假的行程。
  // Phoenix 的 with 方法就地写入，装配时还会改初始设备配置。每轮都从生成值派生私有副本。
  private static SwerveModuleConstants<?, ?, ?> module(
      Mode mode,
      DriveControl control,
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          module) {
    if (module.DriveMotorClosedLoopOutput != ClosedLoopOutputType.Voltage
        || module.SteerMotorClosedLoopOutput != ClosedLoopOutputType.Voltage)
      throw new IllegalArgumentException("生成基线已变，请复核电压参数单位");
    var copy =
        new SwerveModuleConstants<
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
            .withCouplingGearRatio(module.CouplingGearRatio)
            .withWheelRadius(module.WheelRadius)
            .withSteerMotorGains(module.SteerMotorGains.clone())
            .withDriveMotorGains(module.DriveMotorGains.clone())
            .withSteerMotorClosedLoopOutput(control.steer())
            .withDriveMotorClosedLoopOutput(control.drive())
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
    if (mode == Mode.SIM) copy.withCouplingGearRatio(0);
    if (control.drive() == ClosedLoopOutputType.TorqueCurrentFOC) {
      copy.withDriveMotorGains(currentSlot(control.driveGains()));
    }
    if (control.steer() == ClosedLoopOutputType.TorqueCurrentFOC) {
      var gains = control.steerGains();
      var initial = copy.SteerMotorInitialConfigs;
      if (!initial.CurrentLimits.StatorCurrentLimitEnable
          || gains.peakAmps() > initial.CurrentLimits.StatorCurrentLimit)
        throw new IllegalArgumentException("STEER 峰值缺定子保护或超过定子上限");
      initial.TorqueCurrent.withPeakForwardTorqueCurrent(gains.peakAmps())
          .withPeakReverseTorqueCurrent(-gains.peakAmps());
      copy.withSteerMotorGains(currentSlot(gains));
    }
    return copy;
  }

  private static Slot0Configs currentSlot(CurrentGains gains) {
    return new Slot0Configs()
        .withKP(gains.kP())
        .withKD(gains.kD())
        .withKS(gains.kS())
        .withKV(gains.kV());
  }
}
