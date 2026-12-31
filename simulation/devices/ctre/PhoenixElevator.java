// 两台已有 TalonFX 的实际输出共同作用在 WPILib 电梯。行程限位和重力沿用 ElevatorSim。
// 上电零位偏差只作用于原始读数，复位仍由机构通过设备命令完成。
package ctre;

import static ctre.PhoenixSignals.check;

import com.ctre.phoenix6.sim.TalonFXSimState;
import java.util.List;
import org.wpilib.simulation.ElevatorSim;

public final class PhoenixElevator {
  private final List<TalonFXSimState> motors;
  private final ElevatorSim elevator;
  private final double turnsPerMeter;
  private final double initialOffset;

  public PhoenixElevator(
      TalonFXSimState leader,
      TalonFXSimState follower,
      ElevatorSim elevator,
      double turnsPerMeter,
      double offsetMeters) {
    this.motors = List.of(leader, follower);
    this.elevator = elevator;
    this.turnsPerMeter = turnsPerMeter;
    initialOffset = offsetMeters;
    writeSensors();
  }

  public void readOutputs(double supplyVolts) {
    double volts = 0;

    for (var motor : motors) {
      check(motor.setSupplyVoltage(supplyVolts));
      volts += motor.getMotorVoltage();
      check(motor.getLastStatusCode());
    }

    // DCMotor 已含两台电机，在机构正方向取等效平均电压。
    elevator.setInputVoltage(volts / motors.size());
  }

  public void advance(double seconds) {
    elevator.update(seconds);
    writeSensors();
  }

  public record State(double positionMeters, double velocityMps) {}

  /** 物理线程在批末取样，保留转子偏置和单位换算之前的模型读数。 */
  public State state() {
    return new State(elevator.getPosition(), elevator.getVelocity());
  }

  private void writeSensors() {
    double rotations = (elevator.getPosition() + initialOffset) * turnsPerMeter;
    double speed = elevator.getVelocity() * turnsPerMeter;

    for (var motor : motors) {
      check(motor.setRawRotorPosition(rotations));
      check(motor.setRotorVelocity(speed));
    }
  }
}
