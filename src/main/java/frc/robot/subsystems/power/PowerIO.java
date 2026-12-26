// 记录配电模块电压、总电流和主控备用电压。
// 配电模块断开时仍记录主控电压，供电保护按两路读数判断。
package frc.robot.subsystems.power;

import org.littletonrobotics.junction.AutoLog;

public interface PowerIO extends AutoCloseable {
  @AutoLog
  class PowerIOInputs {
    public boolean connected;
    public double voltageVolts;
    public double totalCurrentAmps;
    public double controllerVolts;
  }

  void updateInputs(PowerIOInputs inputs, double motorAmps);

  @Override
  default void close() {}
}
