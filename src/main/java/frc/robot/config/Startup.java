// 在创建设备前读取运行模式与配置，恢复回放日志中的原始身份。
// 文件、元数据和校验和在此只读边界验证，错误身份不能启用硬件。
package frc.robot.config;

import com.google.gson.JsonParser;
import frc.robot.Constants;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.Set;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.Logger;
import org.wpilib.datalog.DataLogReader;
import org.wpilib.system.RobotController;

/** 只读启动决策；源日志身份在任何 IO 构造前恢复。 */
public record Startup(RuntimeIdentity identity, String replayPath) {
  public static Startup load() {
    return switch (Constants.MODE) {
      case REAL -> {
        int secondary = 0;
        Path path = Path.of("/home/systemcore/deploy/robots.json");
        try {
          if (Files.exists(path)) {
            var json = JsonParser.parseString(Files.readString(path)).getAsJsonObject();
            if (json.has("secondaryTeam")) {
              secondary = json.get("secondaryTeam").getAsInt();
            }
          }
        } catch (IOException e) {
          throw new IllegalStateException("Cannot read robots.json", e);
        }
        yield new Startup(RuntimeIdentity.real(RobotController.getTeamNumber(), secondary), "");
      }
      case SIM ->
          new Startup(RuntimeIdentity.sim(System.getProperty("frc.sim.profile", "6766-A")), "");
      case REPLAY -> {
        String path = LogFileUtil.findReplayLog();
        yield new Startup(readReplayIdentity(path), path);
      }
    };
  }

  public static RuntimeIdentity readReplayIdentity(String path) {
    var entries = new HashMap<Integer, String>();
    var metadata = new HashMap<String, String>();
    try {
      var reader = new DataLogReader(path);
      if (!reader.isValid()) {
        throw new IllegalArgumentException("Invalid WPILOG " + path);
      }

      // forEach 按实际记录长度扫描，保留 alpha-8 迭代器会漏掉的短末尾队号。
      reader.forEach(
          record -> {
            if (metadata
                .keySet()
                .containsAll(Set.of("RobotTeam", "RobotProfile", "RobotProfileSHA256"))) {
              return;
            }
            if (record.isStart()) {
              var start = record.getStartData();
              if (start.name.startsWith("/RealMetadata/") && start.type.equals("string")) {
                entries.put(start.entry, start.name.substring("/RealMetadata/".length()));
              }
            } else if (!record.isControl() && entries.containsKey(record.getEntry())) {
              metadata.put(entries.get(record.getEntry()), record.getString());
            }
          });
    } catch (IOException e) {
      throw new IllegalArgumentException("Cannot read replay " + path, e);
    }

    // 完整身份必须齐备，后续 replay 会验证 profile 内容与校验和。
    for (String key : new String[] {"RobotTeam", "RobotProfile", "RobotProfileSHA256"}) {
      if (!metadata.containsKey(key)) {
        throw new IllegalArgumentException(
            "Replay lacks " + key + "; legacy snapshot logs cannot reconstruct raw localization");
      }
    }
    return RuntimeIdentity.replay(
        Integer.parseInt(metadata.get("RobotTeam")),
        metadata.get("RobotProfile"),
        metadata.get("RobotProfileSHA256"));
  }

  public void recordMetadata() {
    Logger.recordMetadata("RobotTeam", Integer.toString(identity.team()));
    identity
        .profile()
        .ifPresent(
            p -> {
              Logger.recordMetadata("RobotProfile", p.json());
              Logger.recordMetadata("RobotProfileSHA256", p.checksum());
              Logger.recordMetadata("CalibrationVersion", p.calibrationVersion());
            });
    Logger.recordMetadata("IdentityError", identity.error());
  }
}
