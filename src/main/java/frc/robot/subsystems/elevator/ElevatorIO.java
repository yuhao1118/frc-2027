// 定义电梯设备输入与电压输出边界，真实与回放共享此接口。
// 仿真内部用官方 ElevatorSim 产生真值，不读估计器或底盘。
package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLog;

/** 电梯 IO 边界：只读传感器、写电压，不做控制决策。 */
public interface ElevatorIO extends AutoCloseable {
  @AutoLog
  class ElevatorIOInputs {
    public double positionMeters;
    public double velocityMps;
    public double appliedVolts;
    public boolean connected;
  }

  default void updateInputs(ElevatorIOInputs inputs) {}

  /** 设置电机电压，边界处钳制到电池电压。 */
  default void setVoltage(double volts) {}

  @Override
  default void close() {}
}
