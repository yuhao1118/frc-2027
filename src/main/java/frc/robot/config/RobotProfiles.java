// 建立实际队号与机器人 profile 的注册表。
// 注册与查询都是纯配置操作，未知队号不加载 Phoenix 设备。
package frc.robot.config;

import frc.robot.config.robots.Profiles;
import java.util.Optional;

/** 纯队号注册表；查询不会加载任何 Phoenix 设备。 */
public final class RobotProfiles {
  private static final RobotProfile PRIMARY = Profiles.primary();

  private RobotProfiles() {}

  public static Optional<RobotProfile> find(int team) {
    if (team == 6766) {
      return Optional.of(PRIMARY);
    }
    return Optional.empty();
  }

  /** SIM 显式选择 profile ID，不虚构队号。 */
  public static RobotProfile simulation(String id) {
    if ("6766-A".equals(id)) {
      return PRIMARY;
    }
    throw new IllegalArgumentException("Unknown simulation profile: " + id);
  }
}
