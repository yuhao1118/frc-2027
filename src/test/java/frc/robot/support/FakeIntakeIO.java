// 由测试显式设置传感器，保存机构实际写出的目标。
// 提供 intake 原始输入与位置/电压输出的测试替身。只模拟 IO 快照边界，不模拟物理积分。
package frc.robot.support;

import frc.robot.subsystems.intake.IntakeIO;

/** Test double for the intake IO snapshot boundary. */
public final class FakeIntakeIO implements IntakeIO {
  public double positionRad;
  public double velocityRadS;
  public double appliedVolts;
  public boolean linebreak = true; // true=通/无料
  public double rollerVolts;
  public double centeringVolts;
  public double rollerAngleRad;
  public double centeringAngleRad;
  public boolean connected = true;
  public double lastPivotTarget = Double.NaN;
  // 最近一次下发是位置目标还是停止。
  public boolean stopped = true;

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.positionRad = positionRad;
    inputs.velocityRadS = velocityRadS;
    inputs.appliedVolts = appliedVolts;
    inputs.linebreak = linebreak;
    inputs.rollerVolts = rollerVolts;
    inputs.centeringVolts = centeringVolts;
    inputs.rollerAngleRad = rollerAngleRad;
    inputs.centeringAngleRad = centeringAngleRad;
    inputs.connected = connected;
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
  public void setRollerVoltage(double volts) {
    rollerVolts = volts;
  }

  @Override
  public void setCenteringVoltage(double volts) {
    centeringVolts = volts;
  }

  @Override
  public void setRollerStop() {
    rollerVolts = 0.0;
    centeringVolts = 0.0;
  }
}
