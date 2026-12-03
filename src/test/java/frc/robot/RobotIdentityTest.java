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
    assertFalse(drive.commissioned());
    assertEquals(TunerConstants6766.FrontLeft.WheelRadius, drive.drive().wheelRadiusMeters());
    assertEquals(TunerConstants6766.BackRight.LocationX, drive.drive().locations().get(3).getX());
    assertEquals(TunerConstants6766.FrontLeft.SpeedAt12Volts, drive.drive().maxModuleVelocity());

    var vision = VisionConfig.combatA();
    assertEquals(3, vision.cameras().size());
    assertTrue(vision.cameras().stream().noneMatch(VisionConfig.Camera::commissioned));

    var lights = LightsConfig.combatA();
    assertFalse(lights.commissioned());
    assertEquals(3, lights.regions().size());
  }

  @Test
  void combatBIsUncommissionedPlaceholder() {
    assertEquals("12429-B", DriveConfig.combatB().id());
    assertFalse(DriveConfig.combatB().commissioned());
    assertEquals(
        TunerConstants12429.BackRight.LocationY,
        DriveConfig.combatB().drive().locations().get(3).getY());
    assertFalse(LightsConfig.combatB().commissioned());
  }
}
