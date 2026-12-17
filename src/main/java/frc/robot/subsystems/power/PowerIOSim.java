// 用各电机实测供电电流之和驱动 WPILib 电池模型。
// 只生成遥测，不改写全局电压。
package frc.robot.subsystems.power;

import org.wpilib.simulation.BatterySim;

final class PowerIOSim implements PowerIO {
  @Override
  public void updateInputs(PowerIOInputs inputs, double motorAmps) {
    inputs.version = 1;
    inputs.present = true;
    inputs.connected = true;
    inputs.totalCurrentAmps = motorAmps;
    inputs.voltageVolts = BatterySim.calculateDefaultBatteryLoadedVoltage(inputs.totalCurrentAmps);
    inputs.controllerVolts = inputs.voltageVolts;
  }
}
