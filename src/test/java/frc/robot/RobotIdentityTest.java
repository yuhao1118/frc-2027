// 覆盖各模块配置工厂可用性、校验和往返与未配置占位。
// Mode 解析依赖运行环境，此处只验证配置工厂。
package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.lights.LightsConfig;
import frc.robot.subsystems.vision.VisionConfig;
import org.junit.jupiter.api.Test;

class RobotIdentityTest {
  @Test
  void combatConfigsAreAvailableAndRoundTrip() {
    var drive = DriveConfig.combatA();
    assertEquals("6766-A", drive.id());
    assertEquals(drive, DriveConfig.fromJson(drive.json()));
    assertEquals(drive.checksum(), DriveConfig.fromJson(drive.json()).checksum());

    var vision = VisionConfig.combatA();
    assertEquals(vision, VisionConfig.fromJson(vision.json()));

    var lights = LightsConfig.combatA();
    assertEquals(lights, LightsConfig.fromJson(lights.json()));
  }

  @Test
  void combatBIsUncommissionedPlaceholder() {
    assertEquals("12429-B", DriveConfig.combatB().id());
    assertFalse(DriveConfig.combatB().commissioned());
    assertFalse(LightsConfig.combatB().commissioned());
  }
}
