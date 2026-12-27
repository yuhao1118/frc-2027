// 定义电梯设备输入与输出边界，真实与回放共享此接口。
// 位置闭环由 TalonFX 完成：这里只读设备状态、下发位置目标或停止，Java 里没有电压计算。
// 电梯用限位堵转复位：真实 IO 持有复位对象，推进方法 reset() 在下面声明。
package frc.robot.subsystems.elevator;

import frc.robot.lib.hardware.ctre.TalonFXPower;
import java.util.OptionalDouble;
import org.littletonrobotics.junction.AutoLog;

/** 电梯 IO 边界：读传感器、写位置目标、停止或复位，不做控制决策。 */
public interface ElevatorIO extends AutoCloseable {
  @AutoLog
  class ElevatorIOInputs extends TalonFXPower.Inputs {
    // 供电数组顺序为主机、从机。
    public ElevatorIOInputs() {
      super(2);
    }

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

  default void setSupplyLimits(OptionalDouble cap) {}

  default void updateInputs(ElevatorIOInputs inputs) {}

  /** 推进复位：真实 IO 转给它持有的复位对象；回放的空 IO 不推进，状态由日志恢复。 */
  default void reset() {}

  /** 设置位置目标（米），IO 边界换算成机构转数后交给 Motion Magic。 */
  default void setPositionMeters(double meters) {}

  /** 停止输出：零电压。 */
  default void setStop() {}

  @Override
  default void close() {}
}
