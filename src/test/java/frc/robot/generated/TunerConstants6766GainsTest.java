// 验证 CombatA 四模块官方生成增益已标定到位：drive 转子单位换算、steer 原值与闭环符号。
// 只读 SwerveModuleConstants 公开字段，不构造硬件、不反射静态字段。
package frc.robot.generated;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.MetersPerSecond;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.subsystems.drive.DriveConfig;
import org.junit.jupiter.api.Test;

/** CombatA TunerConstants 增益与极速的小检查；确认 native 构造应用的就是这些值。 */
class TunerConstants6766GainsTest {
  private static final double DRIVE_RATIO = 6.026785714285714;
  // 旧 AdvantageKit6766 行走轮（轮单位）增益，换算到转子单位后应等于生成值。
  private static final double LEGACY_DRIVE_KP = 0.962235;
  private static final double LEGACY_DRIVE_KS = 0.2568625;
  private static final double LEGACY_DRIVE_KV = 0.73560392;
  private static final double LEGACY_DRIVE_KA = 0.052285212;

  private static SwerveModuleConstants<?, ?, ?>[] modules() {
    return new SwerveModuleConstants<?, ?, ?>[] {
      TunerConstants6766.FrontLeft,
      TunerConstants6766.FrontRight,
      TunerConstants6766.BackLeft,
      TunerConstants6766.BackRight
    };
  }

  @Test
  void driveGainsMatchRotorUnitConversionFromLegacyWheelGains() {
    // 旧轮单位 KP/KV/KA ÷ driveRatio 得转子单位；kS 不随传动换算。四个模块应一致。
    for (var module : modules()) {
      Slot0Configs slot = module.DriveMotorGains;
      assertEquals(LEGACY_DRIVE_KP / DRIVE_RATIO, slot.kP, 1e-12);
      assertEquals(LEGACY_DRIVE_KS, slot.kS, 1e-12);
      assertEquals(LEGACY_DRIVE_KV / DRIVE_RATIO, slot.kV, 1e-12);
      assertEquals(LEGACY_DRIVE_KA / DRIVE_RATIO, slot.kA, 1e-12);
      assertEquals(0, slot.kI);
      assertEquals(0, slot.kD);
    }
  }

  @Test
  void steerGainsMatchLegacySteerGainsUnconverted() {
    // steer 增益作用在方位（齿轮比后），与旧配置同单位，原值迁移；保留 UseClosedLoopSign。
    for (var module : modules()) {
      Slot0Configs slot = module.SteerMotorGains;
      assertEquals(100, slot.kP);
      assertEquals(0, slot.kI);
      assertEquals(0.5, slot.kD);
      assertEquals(0.1, slot.kS);
      assertEquals(2.501277226446281, slot.kV, 1e-12);
      assertEquals(0, slot.kA);
      assertEquals(StaticFeedforwardSignValue.UseClosedLoopSign, slot.StaticFeedforwardSign);
    }
  }

  @Test
  void speedAt12VoltsMatchesCombatAMaxModuleVelocity() {
    // 旧实测极速 5.12 m/s 应同时落在生成常量与 DriveConfig 的 A 控制限速上。
    double expected = TunerConstants6766.kSpeedAt12Volts.in(MetersPerSecond);
    assertEquals(5.12, expected, 1e-12);
    for (var module : modules()) {
      assertEquals(expected, module.SpeedAt12Volts, 1e-12);
    }
    assertEquals(5.12, DriveConfig.combatA().drive().maxModuleVelocity(), 1e-12);
  }
}
