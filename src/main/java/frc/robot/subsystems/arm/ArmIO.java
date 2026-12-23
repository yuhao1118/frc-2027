// 手臂设备输入与位置/duty 输出边界，真实与仿真共享此接口。
// pivot 位置控制归 Phoenix IO（MotionMagicVoltage + native Arm_Cosine），roller 用 DutyCycleOut。
package frc.robot.subsystems.arm;

import frc.robot.lib.hardware.ctre.TalonFXPower;
import java.util.OptionalDouble;
import org.littletonrobotics.junction.AutoLog;

/** 手臂 IO 边界：pivot 位置/速度/电流、roller 电流/角度、连接状态。 */
public interface ArmIO extends AutoCloseable {
  @AutoLog
  class ArmIOInputs extends TalonFXPower.Inputs {
    public ArmIOInputs() {
      super(2);
    }

    public double statorCurrentAmps;
    public double positionRad;
    public double velocityRadS;
    public double appliedVolts;
    public double rollerStatorCurrentAmps;
    public double rollerAppliedVolts;
    public double rollerAngleRad;
    public double encoderRotations;
    public boolean initialized;
    public boolean connected;
  }

  default void setSupplyLimits(OptionalDouble cap) {}

  default void updateInputs(ArmIOInputs inputs) {}

  /** 设置 pivot 位置目标（弧度），IO 边界转机构转数后下发 MotionMagicVoltage。 */
  default void setPivotPositionRad(double rad) {}

  /** 停止 pivot 输出。 */
  default void setPivotStop() {}

  /** 设置 roller duty cycle（-1..1）。 */
  default void setRollerDutyCycle(double duty) {}

  /** 停止 roller 输出。 */
  default void setRollerStop() {}

  @Override
  default void close() {}
}
