// 建立实际队号与机器人 profile 的注册表。
// 注册与查询都是纯配置操作，未知队号不加载 Phoenix 设备。
package frc.robot.config;

import frc.robot.config.robots.Profiles;
import java.util.HashMap;
import java.util.Map;
import java.util.Optional;

/** 纯队号注册表；构造此类不会加载任何 Phoenix 设备。 */
public final class RobotProfiles {
  private final Map<Integer, RobotProfile> profiles;

  public RobotProfiles(int secondaryTeam) {
    if (secondaryTeam < 0 || secondaryTeam == 6766) {
      throw new IllegalArgumentException("Secondary team must be distinct");
    }
    var registry = new HashMap<Integer, RobotProfile>();
    registry.put(6766, Profiles.primary());
    if (secondaryTeam != 0) {
      registry.put(secondaryTeam, Profiles.secondary());
    }
    profiles = Map.copyOf(registry);
  }

  public Optional<RobotProfile> find(int team) {
    return Optional.ofNullable(profiles.get(team));
  }

  /** SIM 显式选择 profile ID，不虚构第二个实际队号。 */
  public static RobotProfile simulation(String id) {
    return switch (id) {
      case "6766-A" -> Profiles.primary();
      case "secondary-B" -> Profiles.secondary();
      default -> throw new IllegalArgumentException("Unknown simulation profile: " + id);
    };
  }
}
