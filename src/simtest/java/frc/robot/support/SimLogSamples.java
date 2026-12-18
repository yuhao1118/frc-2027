// 为日志判据的反例构造驾驶站帧，不启动 HAL 或 Robot。
// 各场景自己填写动作、运动和结果，避免缺失业务证据时意外通过。
package frc.robot.support;

import frc.robot.support.SimLog.Frame;
import org.littletonrobotics.junction.LogTable;

public final class SimLogSamples {
  public static Frame disabled() {
    var data = new LogTable(0);
    data.put("DriverStation/Enabled", false);
    data.put("DriverStation/DSAttached", false);
    return new Frame(data);
  }

  public static Frame teleop() {
    return enabled(0, "TELEOPERATED", "Teleop");
  }

  public static Frame enabled(long timeNanos, String mode, String option) {
    var data = new LogTable(timeNanos);
    data.put("DriverStation/Enabled", true);
    data.put("DriverStation/DSAttached", true);
    data.put("DriverStation/AllianceStation", 4L);
    data.put("DriverStation/RobotMode", mode);
    data.put("DriverStation/OpMode", option);
    return new Frame(data);
  }
}
