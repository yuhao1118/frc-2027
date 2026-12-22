// SIM 复用完整 Phoenix 配置和读取逻辑，行走轴、转向轴在私有配置中解耦。
// 向桌面接线只交出已有设备的模拟端口。物理推进、摆位、观测均由外部环境负责。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.generated.TunerConstants6766;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import java.util.ArrayList;
import java.util.List;

public final class DriveIOSim extends DriveIOPhoenix {
  public record Module(TalonFXSimState drive, TalonFXSimState steer, CANcoderSimState encoder) {}

  public record Ports(Pigeon2SimState pigeon, List<Module> modules) {}

  public DriveIOSim(DriveConfig config, TalonFXLimitWriter limitWriter) {
    super(
        limitWriter,
        config,
        TunerConstants6766.DrivetrainConstants,
        simulationModule(TunerConstants6766.FrontLeft),
        simulationModule(TunerConstants6766.FrontRight),
        simulationModule(TunerConstants6766.BackLeft),
        simulationModule(TunerConstants6766.BackRight));
  }

  public Ports ports() {
    var endpoints = new ArrayList<Module>();
    for (var device : drivetrain.getModules()) {
      endpoints.add(
          new Module(
              device.getDriveMotor().getSimState(),
              device.getSteerMotor().getSimState(),
              device.getEncoder().getSimState()));
    }
    return new Ports(drivetrain.getPigeon2().getSimState(), List.copyOf(endpoints));
  }

  // 模型独立积分舵轴和行走轴，再补偿机械耦合会让原地转舵产生虚假的行程。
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
}
