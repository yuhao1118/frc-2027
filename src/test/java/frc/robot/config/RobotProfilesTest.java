// 验证队号注册、profile 参数校验与未知身份的硬件限制。
// 配置测试不创建真实 CAN 设备。
package frc.robot.config;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

class RobotProfilesTest {
  @Test
  void teamRegistryIsExplicitAndUnknownTeamsCannotCreateHardware() {
    assertTrue(RobotProfiles.find(0).isEmpty());
    assertTrue(RobotProfiles.find(42).isEmpty());
    assertEquals("6766-A", RobotProfiles.find(6766).orElseThrow().id());
    assertFalse(RuntimeIdentity.real(42).permitsHardware());
  }

  @Test
  void replayUsesSavedProfileAndRejectsCorruptedIdentity() {
    var original = RobotProfiles.simulation("6766-A");
    var restored = RuntimeIdentity.replay(0, original.json(), original.checksum());
    assertEquals(original, restored.profile().orElseThrow());
    assertEquals(original.checksum(), restored.profile().orElseThrow().checksum());
    assertEquals("6766-A", restored.profile().orElseThrow().id());
    assertThrows(
        IllegalArgumentException.class,
        () -> RuntimeIdentity.replay(0, original.json() + " ", original.checksum()));
  }
}
