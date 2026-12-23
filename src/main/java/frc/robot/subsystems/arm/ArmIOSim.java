// 只借出由共同 IO 创建的模拟设备，不推进物理或写传感器。
// 设备仍由机构持有，关闭模拟回调后才释放。
package frc.robot.subsystems.arm;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;

public final class ArmIOSim extends ArmIOPhoenix {
  public record Ports(TalonFXSimState pivot, TalonFXSimState roller, CANcoderSimState encoder) {}

  public ArmIOSim(ArmConfig config, TalonFXLimitWriter writer) {
    super(config, writer);
  }

  public Ports ports() {
    return new Ports(
        pivotMotor.getSimState(), rollerMotor.getSimState(), absoluteEncoder.getSimState());
  }
}
