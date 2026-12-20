// 6766 的 MK4i 轮组使用 RemoteCANcoder，行走和转向峰值均为 ±12 V。
// 实车与 SIM 分别拷贝生成配置，隔离 Phoenix 装配时对设备配置的写入。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import frc.robot.generated.TunerConstants6766;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;

public final class DriveIOCombatA extends DriveIOPhoenix {
  private static final double PEAK_VOLTS = 12;

  public DriveIOCombatA(TalonFXLimitWriter limitWriter) {
    super(limitWriter, DriveConfig.combatA(), TunerConstants6766.DrivetrainConstants, modules());
  }

  static SwerveModuleConstants<?, ?, ?>[] modules() {
    return new SwerveModuleConstants<?, ?, ?>[] {
      moduleForA(TunerConstants6766.FrontLeft),
      moduleForA(TunerConstants6766.FrontRight),
      moduleForA(TunerConstants6766.BackLeft),
      moduleForA(TunerConstants6766.BackRight)
    };
  }

  private static SwerveModuleConstants<?, ?, ?> moduleForA(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          module) {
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
            .withSteerMotorClosedLoopOutput(module.SteerMotorClosedLoopOutput)
            .withDriveMotorClosedLoopOutput(module.DriveMotorClosedLoopOutput)
            .withSlipCurrent(module.SlipCurrent)
            .withSpeedAt12Volts(module.SpeedAt12Volts)
            .withDriveMotorType(module.DriveMotorType)
            .withSteerMotorType(module.SteerMotorType)
            .withFeedbackSource(SteerFeedbackType.RemoteCANcoder)
            .withDriveMotorInitialConfigs(module.DriveMotorInitialConfigs.clone())
            .withSteerMotorInitialConfigs(module.SteerMotorInitialConfigs.clone())
            .withEncoderInitialConfigs(module.EncoderInitialConfigs.clone())
            .withSteerInertia(module.SteerInertia)
            .withDriveInertia(module.DriveInertia)
            .withSteerFrictionVoltage(module.SteerFrictionVoltage)
            .withDriveFrictionVoltage(module.DriveFrictionVoltage);
    copy.DriveMotorInitialConfigs.Voltage.withPeakForwardVoltage(PEAK_VOLTS)
        .withPeakReverseVoltage(-PEAK_VOLTS);
    copy.SteerMotorInitialConfigs.Voltage.withPeakForwardVoltage(PEAK_VOLTS)
        .withPeakReverseVoltage(-PEAK_VOLTS);
    return copy;
  }
}
