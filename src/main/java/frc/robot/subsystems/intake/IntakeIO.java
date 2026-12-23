// intake 设备输入与位置/电压输出边界，真实与仿真共享此接口。
// pivot 位置控制归 Phoenix IO（MotionMagicVoltage），roller/centering 用 VoltageOut。
package frc.robot.subsystems.intake;

import frc.robot.lib.hardware.ctre.TalonFXPower;
import java.util.OptionalDouble;
import org.littletonrobotics.junction.AutoLog;

/** intake IO 边界：pivot 位置/速度、linebreak、roller/centering 电压与角度、连接状态。 */
public interface IntakeIO extends AutoCloseable {
  @AutoLog
  class IntakeIOInputs extends TalonFXPower.Inputs {
    public IntakeIOInputs() {
      super(3);
    }

    public double statorCurrentAmps;
    public double positionRad;
    public double velocityRadS;
    public double appliedVolts;
    public double rollerStatorCurrentAmps;
    public double centeringStatorCurrentAmps;
    public boolean linebreak = true; // true=通/无料，false=挡/有料
    public double rollerVolts;
    public double centeringVolts;
    public double rollerAngleRad;
    public double centeringAngleRad;
    public boolean connected;
  }

  default void setSupplyLimits(OptionalDouble cap) {}

  default void updateInputs(IntakeIOInputs inputs) {}

  /** 设置 pivot 位置目标（弧度），IO 边界转机构转数后下发 MotionMagicVoltage。 */
  default void setPivotPositionRad(double rad) {}

  /** 停止 pivot 输出。 */
  default void setPivotStop() {}

  /** 设置 roller 电压。 */
  default void setRollerVoltage(double volts) {}

  /** 设置 centering 电压。 */
  default void setCenteringVoltage(double volts) {}

  /** 停止 roller/centering 输出。 */
  default void setRollerStop() {}

  @Override
  default void close() {}
}
