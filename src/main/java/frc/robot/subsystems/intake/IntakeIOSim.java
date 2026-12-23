// 只借出由共同 IO 创建的模拟设备，不推进物理或写传感器。
// 设备仍由机构持有，关闭模拟回调后才释放。
package frc.robot.subsystems.intake;

import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import org.wpilib.simulation.DIOSim;

public final class IntakeIOSim extends IntakeIOPhoenix {
  public record Ports(
      TalonFXSimState pivot, TalonFXSimState roller, TalonFXSimState centering, DIOSim linebreak) {}

  public IntakeIOSim(IntakeConfig config, TalonFXLimitWriter writer) {
    super(config, writer);
  }

  public Ports ports() {
    return new Ports(
        pivotMotor.getSimState(),
        rollerMotor.getSimState(),
        centeringMotor.getSimState(),
        new DIOSim(linebreak.getChannel()));
  }
}
