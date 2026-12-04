// 提供电梯原始输入与电压输出的测试替身。
// 只模拟 IO 快照边界，不模拟物理积分。
package frc.robot.support;

import frc.robot.subsystems.elevator.ElevatorIO;

/** Test double for the elevator IO snapshot boundary. */
public final class FakeElevatorIO implements ElevatorIO {
  public double positionMeters;
  public double velocityMps;
  public double appliedVolts;
  public boolean connected = true;

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.positionMeters = positionMeters;
    inputs.velocityMps = velocityMps;
    inputs.appliedVolts = appliedVolts;
    inputs.connected = connected;
  }

  @Override
  public void setVoltage(double volts) {
    appliedVolts = volts;
  }
}
