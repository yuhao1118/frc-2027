// 实车配电输入，掉线时保留主控电压。
// 配电模块由此 IO 独占并释放。
package frc.robot.subsystems.power;

import org.wpilib.hardware.hal.util.UncleanStatusException;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.system.RobotController;

final class PowerIOReal implements PowerIO {
  private final PowerDistribution module;

  PowerIOReal(PowerConfig config) {
    module = open(config);
  }

  private static PowerDistribution open(PowerConfig config) {
    try {
      return new PowerDistribution(config.port(), config.id(), config.type());
    } catch (UncleanStatusException unavailable) {
      return null;
    }
  }

  @Override
  public void updateInputs(PowerIOInputs inputs) {
    inputs.present = true;
    inputs.controllerVolts = RobotController.getBatteryVoltage();
    inputs.connected = false;
    inputs.voltageVolts = 0;
    inputs.totalCurrentAmps = 0;
    if (module == null) return;
    try {
      inputs.voltageVolts = module.getVoltage();
      inputs.totalCurrentAmps = module.getTotalCurrent();
    } catch (UncleanStatusException unavailable) {
      return;
    }
    inputs.connected =
        Double.isFinite(inputs.voltageVolts)
            && inputs.voltageVolts >= 4
            && Double.isFinite(inputs.totalCurrentAmps)
            && inputs.totalCurrentAmps >= 0;
  }

  @Override
  public void close() {
    if (module != null) module.close();
  }
}
