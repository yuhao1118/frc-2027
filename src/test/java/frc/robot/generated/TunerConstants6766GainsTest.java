// 验证 CombatA 四模块官方生成增益与输出类型：drive 与 steer 均 Voltage+FOC，drive 基线转子增益。
// 通过四个模块的公开常量核对配置。
package frc.robot.generated;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.MetersPerSecond;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import frc.robot.subsystems.drive.DriveConfig;
import org.junit.jupiter.api.Test;

/** CombatA TunerConstants 增益与输出类型检查；确认 native 构造应用的就是这些值。 */
class TunerConstants6766GainsTest {
  private static SwerveModuleConstants<?, ?, ?>[] modules() {
    return new SwerveModuleConstants<?, ?, ?>[] {
      TunerConstants6766.FrontLeft,
      TunerConstants6766.FrontRight,
      TunerConstants6766.BackLeft,
      TunerConstants6766.BackRight
    };
  }

  @Test
  void driveOutputIsVoltage() {
    // drive 与 steer 均用 Voltage+FOC；四个模块应一致。
    for (var module : modules()) {
      assertEquals(ClosedLoopOutputType.Voltage, module.DriveMotorClosedLoopOutput);
    }
  }

  @Test
  void steerOutputIsVoltage() {
    // steer 保持 Voltage+FOC；四个模块应一致。
    for (var module : modules()) {
      assertEquals(ClosedLoopOutputType.Voltage, module.SteerMotorClosedLoopOutput);
    }
  }

  @Test
  void driveGainsMatchBaselineRotorValues() {
    // drive 增益为转子单位电压值（Voltage 输出）。
    for (var module : modules()) {
      var slot = module.DriveMotorGains;
      assertEquals(0.15965973333333333, slot.kP, 1e-12);
      assertEquals(0.2568625, slot.kS, 1e-12);
      assertEquals(0.12205576154074074, slot.kV, 1e-12);
      assertEquals(0.008675472213333334, slot.kA, 1e-12);
      assertEquals(0, slot.kI);
      assertEquals(0, slot.kD);
    }
  }

  @Test
  void steerGainsMatchBaselineValues() {
    // steer 增益作用在方位（齿轮比后），Voltage 输出；保留 UseClosedLoopSign。
    for (var module : modules()) {
      var slot = module.SteerMotorGains;
      assertEquals(100, slot.kP);
      assertEquals(0, slot.kI);
      assertEquals(0.5, slot.kD);
      assertEquals(0.1, slot.kS);
      assertEquals(2.501277226446281, slot.kV, 1e-12);
      assertEquals(0, slot.kA);
    }
  }

  @Test
  void speedAt12VoltsMatchesCombatAMaxModuleVelocity() {
    // 实测极速 5.12 m/s 应同时落在生成常量与 DriveConfig 的 A 控制限速上。
    double expected = TunerConstants6766.kSpeedAt12Volts.in(MetersPerSecond);
    assertEquals(5.12, expected, 1e-12);
    for (var module : modules()) {
      assertEquals(expected, module.SpeedAt12Volts, 1e-12);
    }
    assertEquals(5.12, DriveConfig.combatA().drive().maxModuleVelocity(), 1e-12);
  }

  @Test
  void combatAIsProLicensed() {
    // Pro 授权开启；A/B 均为 true。
    assertTrue(DriveConfig.combatA().drive().proLicensed());
    assertTrue(DriveConfig.combatB().drive().proLicensed());
  }
}
