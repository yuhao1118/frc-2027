// 按运行模式选择底盘 IO；底盘自己持有位姿估计器，并把估计状态发布给 PoseState。
// 实车代号直接创建真实硬件。SIM 只创建共享设备。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import frc.robot.Constants.Mode;
import frc.robot.generated.TunerConstants12429;
import frc.robot.generated.TunerConstants6766;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import java.util.Optional;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;

/** 底盘装配：模式决定 IO，位姿估计器随 Drive 创建，估计状态发布到传入的 PoseState。 */
public final class DriveAssembly {
  public record Built(Drive drive, Optional<DriveIOSim.Ports> ports) {}

  private DriveAssembly() {}

  public static Built create(
      Mode mode,
      DriveConfig config,
      PoseState poseState,
      PowerState powerState,
      TalonFXLimitWriter limitWriter) {
    Optional<DriveIOSim.Ports> ports = Optional.empty();
    DriveIO io =
        switch (mode) {
          case SIM -> {
            var sim = new DriveIOSim(config, limitWriter);
            ports = Optional.of(sim.ports());
            yield sim;
          }
          case REPLAY -> new DriveIO() {};
          case COMBAT_A ->
              new DriveIOPhoenix(
                  limitWriter,
                  config,
                  TunerConstants6766.DrivetrainConstants,
                  modules(mode, config));
          case COMBAT_B ->
              new DriveIOPhoenix(
                  limitWriter,
                  config,
                  TunerConstants12429.DrivetrainConstants,
                  modules(mode, config));
        };

    var drive =
        new Drive(io, config, RobotState::isDisabled, Timer::getTimestamp, poseState, powerState);
    return new Built(drive, ports);
  }

  static SwerveModuleConstants<?, ?, ?>[] modules(Mode mode, DriveConfig config) {
    config.checkVehicle(mode);

    if (mode == Mode.COMBAT_B) {
      return new SwerveModuleConstants<?, ?, ?>[] {
        module(mode, TunerConstants12429.FrontLeft),
        module(mode, TunerConstants12429.FrontRight),
        module(mode, TunerConstants12429.BackLeft),
        module(mode, TunerConstants12429.BackRight)
      };
    }

    return new SwerveModuleConstants<?, ?, ?>[] {
      module(mode, TunerConstants6766.FrontLeft),
      module(mode, TunerConstants6766.FrontRight),
      module(mode, TunerConstants6766.BackLeft),
      module(mode, TunerConstants6766.BackRight)
    };
  }

  // 模型独立积分舵轴和行走轴，再补偿机械耦合会让原地转舵产生虚假的行程。
  // Phoenix 的 with 方法就地写入，装配时还会改初始设备配置。每轮都从生成值派生私有副本。
  private static SwerveModuleConstants<?, ?, ?> module(
      Mode mode,
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          module) {
    if (module.DriveMotorClosedLoopOutput != ClosedLoopOutputType.Voltage
        || module.SteerMotorClosedLoopOutput != ClosedLoopOutputType.Voltage) {
      throw new IllegalArgumentException("生成基线已变，请复核电压参数单位");
    }

    double couplingRatio = module.CouplingGearRatio;

    if (mode == Mode.SIM) {
      couplingRatio = 0;
    }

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
        .withCouplingGearRatio(couplingRatio)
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
