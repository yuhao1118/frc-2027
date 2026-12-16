// 用底盘负载估计驱动 WPILib 电池模型。
// 只生成遥测，不改写全局电压。
package frc.robot.subsystems.power;

import java.util.function.DoubleSupplier;
import org.wpilib.simulation.BatterySim;

final class PowerIOSim implements PowerIO {
  private final DoubleSupplier load;

  PowerIOSim(DoubleSupplier load) {
    this.load = load;
  }

  @Override
  public void updateInputs(PowerIOInputs inputs) {
    inputs.present = true;
    inputs.connected = true;
    inputs.totalCurrentAmps = load.getAsDouble();
    inputs.voltageVolts = BatterySim.calculateDefaultBatteryLoadedVoltage(inputs.totalCurrentAmps);
    inputs.controllerVolts = inputs.voltageVolts;
  }
}
