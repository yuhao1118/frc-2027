// 定义电梯设备输入与输出边界，真实与回放共享此接口。
// 位置闭环由 TalonFX 完成：这里只读设备状态、下发位置目标或停止，Java 里没有电压计算。
package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLog;

/** 电梯 IO 边界：读传感器、写位置目标或停止，不做控制决策。 */
public interface ElevatorIO extends AutoCloseable {
  @AutoLog
  class ElevatorIOInputs {
    public double positionMeters;
    public double velocityMps;
    public double appliedVolts;
    public double statorCurrentAmps;
    // follower 的电压和电流：验收时核对两台电机是否一起出力。
    public double followerVolts;
    public double followerStatorCurrentAmps;
    public boolean connected;
  }

  default void updateInputs(ElevatorIOInputs inputs) {}

  /** 设置位置目标（米），IO 边界换算成机构转数后交给 Motion Magic。 */
  default void setPositionMeters(double meters) {}

  /** 停止输出：零电压。 */
  default void setStop() {}

  @Override
  default void close() {}
}
