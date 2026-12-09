// 提供电梯原始输入与输出的测试替身。
// 只模拟 IO 快照边界：记录最近一次下发的位置目标或停止，不做物理积分。
package frc.robot.support;

import frc.robot.subsystems.elevator.ElevatorIO;

/** Test double for the elevator IO snapshot boundary. */
public final class FakeElevatorIO implements ElevatorIO {
  public double positionMeters;
  public double velocityMps;
  public boolean connected = true;
  // 最近一次下发：位置目标（米），停止后为 NaN。
  public double targetMeters = Double.NaN;
  public boolean stopped = true;

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.positionMeters = positionMeters;
    inputs.velocityMps = velocityMps;
    inputs.connected = connected;
  }

  @Override
  public void setPositionMeters(double meters) {
    targetMeters = meters;
    stopped = false;
  }

  @Override
  public void setStop() {
    stopped = true;
    targetMeters = Double.NaN;
  }
}
