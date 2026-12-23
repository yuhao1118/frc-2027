// 保存 PowerManager 调度后发布的一份全车供电快照。
// 各机构在输出阶段只读当前档位，读取不触发计算或设备写入。
package frc.robot.robotstate;

import frc.robot.subsystems.power.PowerManager.Load;
import frc.robot.subsystems.power.PowerManager.Snapshot;
import frc.robot.subsystems.power.PowerProfile;
import org.littletonrobotics.junction.Logger;

public final class PowerState {
  private Snapshot latest =
      new Snapshot(
          PowerProfile.NORMAL,
          PowerProfile.NORMAL,
          "NOT_PUBLISHED",
          Double.NaN,
          new Load(0, 0, 0),
          true);

  public void accept(Snapshot snapshot) {
    latest = snapshot;
    Logger.recordOutput("RobotState/Power/Intent", snapshot.intent().name());
    Logger.recordOutput("RobotState/Power/Profile", snapshot.profile().name());
    Logger.recordOutput("RobotState/Power/Reason", snapshot.reason());
    Logger.recordOutput("RobotState/Power/VoltageVolts", snapshot.voltageVolts());
    Logger.recordOutput("RobotState/Power/SupplyCurrentAmps", snapshot.motors().amps());
    Logger.recordOutput("RobotState/Power/ValidMotors", snapshot.motors().valid());
    Logger.recordOutput("RobotState/Power/MotorCount", snapshot.motors().count());
    Logger.recordOutput("RobotState/Power/MissingInputs", snapshot.missingInputs());
  }

  public PowerProfile getProfile() {
    return latest.profile();
  }

  public Snapshot getSnapshot() {
    return latest;
  }
}
