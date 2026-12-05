// 覆盖模块配置工厂、官方参数投影与未标定状态。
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
    // r2：CombatA 已迁移 2026 硬件参数并 commissioned=true（仅底盘，实车驱动仍需授权）。
    assertTrue(drive.commissioned());
    assertEquals("KrakenX60", drive.drive().motor());
    assertEquals(TunerConstants6766.FrontLeft.WheelRadius, drive.drive().wheelRadiusMeters());
    assertEquals(TunerConstants6766.BackRight.LocationX, drive.drive().locations().get(3).getX());
    // 极速 5.12 来自旧控制数据，独立于生成派生的 SpeedAt12Volts（native 闭环忽略后者）。
    assertEquals(5.12, drive.drive().maxModuleVelocity());

    var vision = VisionConfig.combatA();
    assertEquals(3, vision.cameras().size());
    assertTrue(vision.cameras().stream().noneMatch(VisionConfig.Camera::commissioned));

    var lights = LightsConfig.combatA();
    assertFalse(lights.commissioned());
    assertEquals(3, lights.regions().size());
  }

  @Test
  void combatBIsUncommissionedPlaceholder() {
    var b = DriveConfig.combatB();
    assertEquals("12429-B", b.id());
    assertFalse(b.commissioned());
    // CombatB 保持原 Falcon 示例，不随 CombatA 迁移改变。
    assertEquals("Falcon500", b.drive().motor());
    assertEquals(TunerConstants12429.BackRight.LocationY, b.drive().locations().get(3).getY());
    assertFalse(LightsConfig.combatB().commissioned());
  }
}
