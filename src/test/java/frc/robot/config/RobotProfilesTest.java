// 验证队号注册、profile 参数校验与未知身份的硬件限制。
// 配置测试不创建真实 CAN 设备。
package frc.robot.config;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

class RobotProfilesTest {
  @Test
  void teamRegistryIsExplicitAndUnknownTeamsCannotCreateHardware() {
    assertTrue(new RobotProfiles(0).find(0).isEmpty());
    assertTrue(new RobotProfiles(0).find(42).isEmpty());
    assertEquals("6766-A", new RobotProfiles(0).find(6766).orElseThrow().id());
    // Test-only team fixture is not a deployment default.
    assertEquals("secondary-B", new RobotProfiles(1234).find(1234).orElseThrow().id());
    assertFalse(RuntimeIdentity.real(42, 0).permitsHardware());
    assertThrows(IllegalArgumentException.class, () -> new RobotProfiles(6766));
  }

  @Test
  void replayUsesSavedProfileAndRejectsCorruptedIdentity() {
    var original = RobotProfiles.simulation("secondary-B");
    var restored = RuntimeIdentity.replay(0, original.json(), original.checksum());
    assertEquals(original, restored.profile().orElseThrow());
    assertEquals(original.checksum(), restored.profile().orElseThrow().checksum());
    assertEquals("secondary-B", restored.profile().orElseThrow().id());
    assertThrows(
        IllegalArgumentException.class,
        () -> RuntimeIdentity.replay(0, original.json() + " ", original.checksum()));
  }
}
