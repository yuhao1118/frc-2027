// 记录配电模块电压、总电流和主控备用电压。
// present 区分旧日志缺表与硬件故障。
package frc.robot.subsystems.power;

import org.littletonrobotics.junction.AutoLog;

public interface PowerIO extends AutoCloseable {
  @AutoLog
  class PowerIOInputs {
    public boolean present;
    public boolean connected;
    public double voltageVolts;
    public double totalCurrentAmps;
    public double controllerVolts;
  }

  void updateInputs(PowerIOInputs inputs);

  @Override
  default void close() {}
}
