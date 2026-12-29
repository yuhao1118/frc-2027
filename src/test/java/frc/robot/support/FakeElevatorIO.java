// 提供电梯原始输入与输出的测试替身。
// 只模拟 IO 快照边界：记录最近一次下发的位置目标或停止，不做物理积分；复位由测试决定何时完成。
package frc.robot.support;

import frc.robot.subsystems.elevator.ElevatorIO;
import java.util.OptionalDouble;

/** 电梯 IO 的测试替身：位置由测试直接设置，复位状态由测试直接设置。 */
public final class FakeElevatorIO implements ElevatorIO {
  public double positionMeters;
  public double velocityMps;
  public boolean connected = true;

  // 复位状态：默认已复位；验证复位流程的测试把它改成 false。
  public boolean initialized = true;
  public boolean resetTimedOut;

  // 复位被调用的次数：验证复位期间每个周期都在推进复位。
  public int resetCalls;

  // 最近一次下发：位置目标（米），停止后为 NaN。
  public double targetMeters = Double.NaN;
  public boolean stopped = true;

  public int submissions;
  public final String[] limitStatus = new ElevatorIOInputs().limitStatus;
  public OptionalDouble cap;

  @Override
  public void setSupplyLimits(OptionalDouble cap) {
    this.cap = cap;
    submissions++;
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.positionMeters = positionMeters;
    inputs.velocityMps = velocityMps;
    inputs.initialized = initialized;
    inputs.resetTimedOut = resetTimedOut;
    inputs.connected = connected;

    for (int i = 0; i < 2; i++) {
      inputs.limitStatus[i] = limitStatus[i];
      inputs.supplyValid[i] = connected;
      inputs.supplyCurrentAmps[i] = 9 + i;
    }
  }

  @Override
  public void reset() {
    resetCalls++;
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
