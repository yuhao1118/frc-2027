// 从选中的 profile 建立每台底盘独立的 Phoenix 原生配置。
// 不修改共享生成常量，设备创建由 IOFactory 决定是否获准。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.swerve.*;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.*;
import frc.robot.config.RobotProfile;
import frc.robot.generated.TunerConstants;

/** 每实例的原生配置；生成的共享常量从不被修改。 */
final class PhoenixConfiguration {
  private PhoenixConfiguration() {}

  static TunerConstants.TunerSwerveDrivetrain create(RobotProfile p) {
    var d = p.drive();
    var pigeon = new Pigeon2Configuration();
    pigeon.MountPose.MountPoseYaw = d.pigeonYawDegrees();
    pigeon.MountPose.MountPosePitch = d.pigeonPitchDegrees();
    pigeon.MountPose.MountPoseRoll = d.pigeonRollDegrees();
    var factory = moduleFactory(d);
    var modules = modules(p, factory);
    return new TunerConstants.TunerSwerveDrivetrain(
        new SwerveDrivetrainConstants()
            .withNetwork(new CANBus(d.canBus()))
            .withPigeon2Id(d.pigeonId())
            .withPigeon2Configs(pigeon),
        d.odometryHz(),
        modules);
  }

  private static SwerveModuleConstantsFactory<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      moduleFactory(RobotProfile.DriveModel model) {
    // 设备电流保护与反馈授权在配置边界确定，不修改共享生成配置。
    var drive = new TalonFXConfiguration();
    drive.CurrentLimits.SupplyCurrentLimit = 40;
    drive.CurrentLimits.SupplyCurrentLimitEnable = true;
    var steer = new TalonFXConfiguration();
    steer.CurrentLimits.StatorCurrentLimit = 40;
    steer.CurrentLimits.StatorCurrentLimitEnable = true;
    steer.CurrentLimits.SupplyCurrentLimit = 20;
    steer.CurrentLimits.SupplyCurrentLimitEnable = true;

    SteerFeedbackType feedback = SteerFeedbackType.RemoteCANcoder;
    if (model.proLicensed()) {
      feedback = SteerFeedbackType.FusedCANcoder;
    }

    return new SwerveModuleConstantsFactory<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
        .withDriveMotorGearRatio(model.driveRatio())
        .withSteerMotorGearRatio(model.steerRatio())
        .withCouplingGearRatio(model.couplingRatio())
        .withWheelRadius(model.wheelRadiusMeters())
        .withDriveMotorGains(
            new Slot0Configs()
                .withKP(model.driveKP())
                .withKS(model.driveKS())
                .withKV(model.driveKV())
                .withKA(0))
        .withSteerMotorGains(
            new Slot0Configs()
                .withKP(model.steerKP())
                .withKD(model.steerKD())
                .withKS(.1)
                .withKV(1.59))
        .withDriveMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
        .withSteerMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
        .withDriveMotorType(DriveMotorArrangement.TalonFX_Integrated)
        .withSteerMotorType(SteerMotorArrangement.TalonFX_Integrated)
        .withFeedbackSource(feedback)
        .withSlipCurrent(model.slipCurrentAmps())
        .withSpeedAt12Volts(model.maxModuleVelocity())
        .withDriveMotorInitialConfigs(drive)
        .withSteerMotorInitialConfigs(steer)
        .withEncoderInitialConfigs(new CANcoderConfiguration())
        .withSteerInertia(.01)
        .withDriveInertia(.035)
        .withSteerFrictionVoltage(.2)
        .withDriveFrictionVoltage(.2);
  }

  private static SwerveModuleConstants<?, ?, ?>[] modules(
      RobotProfile p,
      SwerveModuleConstantsFactory<
              TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          factory) {
    var modules = new SwerveModuleConstants<?, ?, ?>[4];
    var locations = p.drive().moduleTranslations();
    for (int i = 0; i < 4; i++) {
      var m = p.modules().get(i);
      modules[i] =
          factory.createModuleConstants(
              m.steerId(),
              m.driveId(),
              m.encoderId(),
              m.offsetRotations(),
              locations[i].getX(),
              locations[i].getY(),
              m.driveInverted(),
              m.steerInverted(),
              m.encoderInverted());
    }
    return modules;
  }
}
