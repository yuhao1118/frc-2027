// 定义全工程运行模式和控制周期，作为启动与调度的公共约定。
// 硬件参数留在机器人 profile，模块调参留在各模块常量中。
package frc.robot;

import org.wpilib.framework.RobotBase;

public final class Constants {
  private Constants() {}

  public static final double LOOP_PERIOD_SECONDS = 0.01;

  public enum Mode {
    REAL,
    SIM,
    REPLAY
  }

  public static final Mode MODE = runtimeMode();

  private static Mode runtimeMode() {
    if (RobotBase.isReal()) {
      return Mode.REAL;
    }
    if (System.getenv("AKIT_LOG_PATH") != null) {
      return Mode.REPLAY;
    }
    return Mode.SIM;
  }
}
