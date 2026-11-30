// 冻结启动时的模式、队号、profile 及硬件许可。
// 回放使用源日志的完整标定身份，防止被当前机器配置覆盖。
package frc.robot.config;

import frc.robot.Constants.Mode;
import java.util.Optional;

/** 启动时冻结的身份；回放恢复完整标定，而非当前注册表默认值。 */
public record RuntimeIdentity(Mode mode, int team, Optional<RobotProfile> profile, String error) {
  public static RuntimeIdentity real(int team) {
    var found = RobotProfiles.find(team);
    String error = "";
    if (found.isEmpty()) {
      error = "Unregistered team " + team;
    }
    return new RuntimeIdentity(Mode.REAL, team, found, error);
  }

  public static RuntimeIdentity sim(String id) {
    return new RuntimeIdentity(Mode.SIM, 6766, Optional.of(RobotProfiles.simulation(id)), "");
  }

  public static RuntimeIdentity replay(int originalTeam, String profileJson, String checksum) {
    if (!RobotProfile.sha256(profileJson).equals(checksum)) {
      throw new IllegalArgumentException("Replay profile checksum mismatch");
    }
    return new RuntimeIdentity(
        Mode.REPLAY, originalTeam, Optional.of(RobotProfile.fromJson(profileJson)), "");
  }

  public boolean permitsHardware() {
    return mode == Mode.REAL && profile.isPresent() && profile.get().commissioned();
  }
}
