// 定义电梯设备输入与输出边界，真实与回放共享此接口。
// 位置闭环由 TalonFX 完成：这里只读设备状态、下发位置目标或停止，Java 里没有电压计算。
// 电梯用限位堵转复位，接口继承 LimitReset。
package frc.robot.subsystems.elevator;

import frc.robot.lib.hardware.io.LimitReset;
import org.littletonrobotics.junction.AutoLog;

/** 电梯 IO 边界：读传感器、写位置目标、停止或复位，不做控制决策。 */
public interface ElevatorIO extends LimitReset, AutoCloseable {
  @AutoLog
  class ElevatorIOInputs {
    public double positionMeters;
    public double velocityMps;
    public double appliedVolts;
    public double statorCurrentAmps;
    // follower 的电压和电流：验收时核对两台电机是否一起出力。
    public double followerVolts;
    public double followerStatorCurrentAmps;
    // 复位状态：位置读数是否可信、复位是否超时。
    public boolean initialized;
    public boolean resetTimedOut;
    public boolean connected;
  }

  default void updateInputs(ElevatorIOInputs inputs) {}

  /** 回放的空 IO 不推进复位：状态由日志恢复。 */
  @Override
  default void reset() {}

  /** 设置位置目标（米），IO 边界换算成机构转数后交给 Motion Magic。 */
  default void setPositionMeters(double meters) {}

  /** 停止输出：零电压。 */
  default void setStop() {}

  @Override
  default void close() {}
}
