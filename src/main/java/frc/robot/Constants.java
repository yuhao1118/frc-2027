// 定义全工程运行模式（含机器人代号）和控制周期，作为启动与调度的公共约定。
// 硬件参数留在各模块配置，模块调参留在各模块常量中；模式在启动时一次解析。
package frc.robot;

import org.wpilib.framework.RobotBase;
import org.wpilib.system.RobotController;

public final class Constants {
  private Constants() {}

  public static final double LOOP_PERIOD_SECONDS = 0.01;

  // CombatA/B 队号；实车按队号落到代号直接创建真实硬件。
  public static final int TEAM_COMBAT_A = 6766;
  public static final int TEAM_COMBAT_B = 12429;

  /** 运行模式：实车代号（COMBAT_A/B）或仿真/回放。 */
  public enum Mode {
    COMBAT_A,
    COMBAT_B,
    SIM,
    REPLAY
  }

  public static final Mode MODE = resolveMode();

  // 实车按队号选代号（未知队号默认 A）；否则按环境选 SIM/REPLAY。
  private static Mode resolveMode() {
    if (RobotBase.isReal()) {
      int team = RobotController.getTeamNumber();

      if (team == TEAM_COMBAT_B) {
        return Mode.COMBAT_B;
      }

      return Mode.COMBAT_A;
    }

    if (System.getenv("AKIT_LOG_PATH") != null) {
      return Mode.REPLAY;
    }

    return Mode.SIM;
  }
}
