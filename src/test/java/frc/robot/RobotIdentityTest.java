// 覆盖模块配置工厂、官方参数投影与 A/B 同型结构。
// 测试读取 A/B 模型不创建运动设备，不依赖运行模式解析。
package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.generated.TunerConstants12429;
import frc.robot.generated.TunerConstants6766;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.lights.LightsConfig;
import frc.robot.subsystems.vision.VisionConfig;
import org.junit.jupiter.api.Test;

class RobotIdentityTest {
  @Test
  void combatConfigsUseOfficialGeometryWithoutCreatingDevices() {
    var drive = DriveConfig.combatA();
    assertEquals("6766-A", drive.id());
    // A 已迁移 2026 硬件参数（KrakenX60）。
    assertEquals("KrakenX60", drive.drive().motor());
    assertEquals(TunerConstants6766.FrontLeft.WheelRadius, drive.drive().wheelRadiusMeters());
    assertEquals(TunerConstants6766.BackRight.LocationX, drive.drive().locations().get(3).getX());
    // 极速 5.12 来自旧控制数据，独立于生成派生的 SpeedAt12Volts（native 闭环忽略后者）。
    assertEquals(5.12, drive.drive().maxModuleVelocity());

    var vision = VisionConfig.combatA();
    assertEquals(3, vision.cameras().size());

    var lights = LightsConfig.combatA();
    assertEquals(3, lights.regions().size());
  }

  @Test
  void combatBIsSameTypeBaselineAsA() {
    var b = DriveConfig.combatB();
    assertEquals("12429-B", b.id());
    // B 与 A 同型基线：同型号 KrakenX60、同质量/惯量/极速；非 B 实测。
    assertEquals("KrakenX60", b.drive().motor());
    assertEquals(46.2, b.drive().massKg());
    assertEquals(10.11099365, b.drive().inertiaKgMetersSquared());
    assertEquals(5.12, b.drive().maxModuleVelocity());
    // 几何来自 B 独立生成常量（swerve-b.json 与 swerve.json 同结构，仅 team_number 不同）。
    assertEquals(TunerConstants12429.BackRight.LocationY, b.drive().locations().get(3).getY());
    assertEquals(3, LightsConfig.combatB().regions().size());
  }
}
