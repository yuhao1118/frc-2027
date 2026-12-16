// 电源管理每周期发布一次预算结果。
// 底盘只读当前比例，不缓存第二份状态。
package frc.robot.robotstate;

import org.littletonrobotics.junction.Logger;

public final class PowerState {
  public enum Level {
    NORMAL,
    CONSERVE,
    CRITICAL
  }

  private Level level = Level.NORMAL;
  private double driveScale = 1;

  public void accept(Level level, double driveScale) {
    this.level = level;
    this.driveScale = driveScale;
    Logger.recordOutput("RobotState/Power/Level", level.name());
    Logger.recordOutput("RobotState/Power/DriveScale", driveScale);
  }

  public Level level() {
    return level;
  }

  public double driveScale() {
    return driveScale;
  }
}
