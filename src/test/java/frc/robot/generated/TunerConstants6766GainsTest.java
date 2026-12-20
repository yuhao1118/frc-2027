// 按 6766 架空试车记录检查 MK4i 四轮接线、零位与传动。
// 核对实车使用的电压闭环和限流，避免误用辨识候选值。
package frc.robot.generated;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.MetersPerSecond;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import java.util.List;
import org.junit.jupiter.api.Test;

class TunerConstants6766GainsTest {
  private static final List<
          SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>>
      MODULES =
          List.of(
              TunerConstants6766.FrontLeft,
              TunerConstants6766.FrontRight,
              TunerConstants6766.BackLeft,
              TunerConstants6766.BackRight);

  @Test
  void moduleWiringMatchesTheCalibratedChassis() {
    assertEquals("can_s1", TunerConstants6766.DrivetrainConstants.Network.getName());
    assertEquals(30, TunerConstants6766.DrivetrainConstants.Pigeon2Id);
    // 车头为 +X，车左为 +Y。偏置已扣除设备先前的磁偏置，单位为圈。
    assertModule(TunerConstants6766.FrontLeft, 7, 8, 11, -0.4287109375, 0.301361, 0.301361);
    assertModule(TunerConstants6766.FrontRight, 3, 4, 10, -0.234130859375, 0.301361, -0.301361);
    assertModule(TunerConstants6766.BackLeft, 5, 6, 12, 0.107421875, -0.301361, 0.301361);
    assertModule(TunerConstants6766.BackRight, 1, 2, 9, -0.356689453125, -0.301361, -0.301361);
  }

  private static void assertModule(
      SwerveModuleConstants<?, ?, ?> module,
      int driveId,
      int steerId,
      int encoderId,
      double offset,
      double xMeters,
      double yMeters) {
    assertEquals(driveId, module.DriveMotorId);
    assertEquals(steerId, module.SteerMotorId);
    assertEquals(encoderId, module.EncoderId);
    assertEquals(offset, module.EncoderOffset, 1e-12);
    assertEquals(xMeters, module.LocationX, 1e-12);
    assertEquals(yMeters, module.LocationY, 1e-12);
    assertEquals(yMeters < 0, module.DriveMotorInverted);
    assertTrue(module.SteerMotorInverted);
    assertFalse(module.EncoderInverted);
  }

  @Test
  void allModulesUseMk4iL3TransmissionAndCurrentLimits() {
    assertEquals(5.21, TunerConstants6766.kSpeedAt12Volts.in(MetersPerSecond), 1e-12);
    for (var module : MODULES) {
      assertEquals(0.0508, module.WheelRadius, 1e-12);
      assertEquals(6.122448979591837, module.DriveMotorGearRatio, 1e-12);
      assertEquals(21.428571428571427, module.SteerMotorGearRatio, 1e-12);
      assertEquals(3.5714285714285716, module.CouplingGearRatio, 1e-12);
      assertEquals(5.21, module.SpeedAt12Volts, 1e-12);
      assertEquals(60, module.SlipCurrent);
      var drive = module.DriveMotorInitialConfigs.CurrentLimits;
      assertTrue(drive.SupplyCurrentLimitEnable);
      assertEquals(70, drive.SupplyCurrentLimit);
      var steer = module.SteerMotorInitialConfigs.CurrentLimits;
      assertTrue(steer.StatorCurrentLimitEnable);
      assertEquals(60, steer.StatorCurrentLimit);
    }
  }

  @Test
  void driveGainsMatchInstalledRotorValues() {
    // drive 增益为转子单位电压值（Voltage 输出）。
    for (var module : MODULES) {
      assertEquals(ClosedLoopOutputType.Voltage, module.DriveMotorClosedLoopOutput);
      var slot = module.DriveMotorGains;
      assertEquals(0.2, slot.kP);
      assertEquals(0, slot.kI);
      assertEquals(0, slot.kD);
      assertEquals(0, slot.kS);
      assertEquals(0.120, slot.kV);
      assertEquals(0, slot.kA);
    }
  }

  @Test
  void steerGainsMatchInstalledAzimuthValues() {
    // steer 增益作用在方位（齿轮比后），Voltage 输出；保留 UseClosedLoopSign。
    for (var module : MODULES) {
      assertEquals(ClosedLoopOutputType.Voltage, module.SteerMotorClosedLoopOutput);
      var slot = module.SteerMotorGains;
      assertEquals(100, slot.kP);
      assertEquals(0, slot.kI);
      assertEquals(0.5, slot.kD);
      assertEquals(0.1, slot.kS);
      assertEquals(1.99, slot.kV);
      assertEquals(0, slot.kA);
      assertEquals(StaticFeedforwardSignValue.UseClosedLoopSign, slot.StaticFeedforwardSign);
    }
  }
}
