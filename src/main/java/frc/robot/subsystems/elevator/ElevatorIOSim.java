// 用官方 ElevatorSim（gravity=true）积分电梯真值，独立于估计器与定位。
// 只产生位置/速度/电压输入，按 Constants 固定控制周期推进物理，不直接访问 CAN 或时钟。
package frc.robot.subsystems.elevator;

import frc.robot.Constants;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;

/** 仿真电梯 IO：内部持官方 ElevatorSim，按 dt 推进并读真值。 */
public final class ElevatorIOSim implements ElevatorIO {
  private final ElevatorSim sim;
  private double appliedVolts;

  public ElevatorIOSim(ElevatorConfig config) {
    DCMotor motor = motorFor(config);
    sim =
        new ElevatorSim(
            motor,
            config.gearing(),
            config.carriageMassKg(),
            config.spoolRadiusMeters(),
            config.minMeters(),
            config.maxMeters(),
            config.gravity(),
            config.minMeters());
  }

  // 多电机叠加用 DCMotor 工厂；KrakenX60Foc 对应 mock 假设的 FOC 电机模型。
  private static DCMotor motorFor(ElevatorConfig config) {
    return switch (config.motorModel()) {
      case "KrakenX60Foc" -> DCMotor.getKrakenX60Foc(config.motorCount());
      case "KrakenX60" -> DCMotor.getKrakenX60(config.motorCount());
      case "Falcon500" -> DCMotor.getFalcon500(config.motorCount());
      default -> throw new IllegalArgumentException("Unsupported motor " + config.motorModel());
    };
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    // 主循环周期推进物理；dt 取工程单一控制周期，与 TimedRobot 一致。
    sim.update(Constants.LOOP_PERIOD_SECONDS);
    inputs.positionMeters = sim.getPosition();
    inputs.velocityMps = sim.getVelocity();
    inputs.appliedVolts = appliedVolts;
    inputs.connected = true;
  }

  @Override
  public void setVoltage(double volts) {
    // ElevatorSim.setInputVoltage 已 clamp 到电池电压，这里只缓存记录值。
    appliedVolts = volts;
    sim.setInputVoltage(volts);
  }
}
