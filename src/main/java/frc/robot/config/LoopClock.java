// 每周期记录时间和禁用状态，供控制与命令共用同一快照。
// 回放恢复原始周期输入，算法无需直接读取系统时钟。
package frc.robot.config;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;

/** 输入在采样前记录一次；回放由源日志提供原始周期时间戳。 */
public final class LoopClock {
  @AutoLog
  public static class ClockInputs {
    public double timestampSeconds;
    public boolean disabled;
  }

  private final ClockInputsAutoLogged inputs = new ClockInputsAutoLogged();

  public void update() {
    inputs.timestampSeconds = Timer.getTimestamp();
    inputs.disabled = RobotState.isDisabled();
    Logger.processInputs("Runtime/Clock", inputs);
  }

  public double now() {
    return inputs.timestampSeconds;
  }

  public boolean disabled() {
    return inputs.disabled;
  }
}
