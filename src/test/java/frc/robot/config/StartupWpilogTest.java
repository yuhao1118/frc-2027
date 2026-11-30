// 验证启动从真实 WPILOG 元数据恢复源机器人的完整身份。
// 测试覆盖 profile 校验和及源身份优先于本机配置的约束。
package frc.robot.config;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.config.robots.Profiles;
import java.nio.file.*;
import org.junit.jupiter.api.*;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.hardware.hal.HAL;

class StartupWpilogTest {
  @TempDir Path folder;

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  private Path write(RobotProfile p, String checksum, boolean complete) {
    var file = folder.resolve(p.id() + ".wpilog");
    var writer = new WPILOGWriter(file.toString(), WPILOGWriter.AdvantageScopeOpenBehavior.NEVER);
    writer.start();
    var table = new LogTable(1_000_000_000L);
    table.put("RealMetadata/RobotTeam", "6766");
    table.put("RealMetadata/RobotProfile", p.json());
    if (complete) {
      table.put("RealMetadata/RobotProfileSHA256", checksum);
    }
    writer.putTable(table);
    writer.end();
    return file;
  }

  @Test
  void nativeLogRestoresSavedProfileRatherThanCurrentSimulationSelection() {
    var p = Profiles.secondary();
    System.setProperty("frc.sim.profile", "6766-A");
    try {
      var restored = Startup.readReplayIdentity(write(p, p.checksum(), true).toString());
      assertEquals(6766, restored.team());
      assertEquals(p, restored.profile().orElseThrow());
      assertFalse(restored.permitsHardware());
    } finally {
      System.clearProperty("frc.sim.profile");
    }
  }

  @Test
  void incompleteCorruptAndInvalidLogsFailBeforeConstructingIO() throws Exception {
    var p = Profiles.primary();
    assertThrows(
        IllegalArgumentException.class,
        () -> Startup.readReplayIdentity(write(p, "bad", true).toString()));
    assertThrows(
        IllegalArgumentException.class,
        () -> Startup.readReplayIdentity(write(p, p.checksum(), false).toString()));
    var invalid = folder.resolve("invalid.wpilog");
    Files.writeString(invalid, "not a WPILOG");
    assertThrows(
        IllegalArgumentException.class, () -> Startup.readReplayIdentity(invalid.toString()));
  }
}
