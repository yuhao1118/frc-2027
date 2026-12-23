// 记录配电模块电压、总电流和主控备用电压。
// present 区分旧日志缺表与硬件故障。
package frc.robot.subsystems.power;

import org.littletonrobotics.junction.AutoLog;

public interface PowerIO extends AutoCloseable {
  @AutoLog
  class PowerIOInputs {
    // 0 表示旧日志没有逐台供电电流，不能按缺测触发保护。
    public int version;
    public boolean present;
    public boolean connected;
    public double voltageVolts;
    public double totalCurrentAmps;
    public double controllerVolts;
  }

  void updateInputs(PowerIOInputs inputs, double motorAmps);

  @Override
  default void close() {}
}
