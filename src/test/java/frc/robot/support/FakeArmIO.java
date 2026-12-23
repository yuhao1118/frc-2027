// 由测试显式设置传感器，保存机构实际写出的目标。
// 提供手臂原始输入与位置/duty 输出的测试替身。只模拟 IO 快照边界，不模拟物理积分。
package frc.robot.support;

import frc.robot.subsystems.arm.ArmIO;

/** Test double for the arm IO snapshot boundary. */
public final class FakeArmIO implements ArmIO {
  public boolean initialized = true;
  public double positionRad = Math.PI;
  public double velocityRadS;
  public double appliedVolts;
  public double rollerStatorCurrentAmps;
  public double rollerAppliedVolts;
  public double rollerAngleRad;
  public boolean connected = true;
  public double lastPivotTarget = Double.NaN;
  // 最近一次下发是位置目标还是停止。
  public boolean stopped = true;
  public double lastRollerDuty = Double.NaN;

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    inputs.positionRad = positionRad;
    inputs.velocityRadS = velocityRadS;
    inputs.appliedVolts = appliedVolts;
    inputs.rollerStatorCurrentAmps = rollerStatorCurrentAmps;
    inputs.rollerAppliedVolts = rollerAppliedVolts;
    inputs.rollerAngleRad = rollerAngleRad;
    inputs.connected = connected;
    inputs.initialized = initialized;
  }

  @Override
  public void setPivotPositionRad(double rad) {
    lastPivotTarget = rad;
    stopped = false;
  }

  @Override
  public void setPivotStop() {
    appliedVolts = 0.0;
    stopped = true;
  }

  @Override
  public void setRollerDutyCycle(double duty) {
    lastRollerDuty = duty;
    rollerAppliedVolts = duty * 12.0;
  }

  @Override
  public void setRollerStop() {
    rollerAppliedVolts = 0.0;
  }
}
