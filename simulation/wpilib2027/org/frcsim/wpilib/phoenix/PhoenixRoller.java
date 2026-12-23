// 独立滚轮只有等效转动惯量和轴速。阻挡时约束轴速，堵转电流由设备自己计算。
// 在设备批末推进一次，不参与车身接触，也不再给车身增加一份滚轮质量。
package org.frcsim.wpilib.phoenix;

public final class PhoenixRoller {
  private final PhoenixJointMotor motor;
  private final double inertia;
  private double angle;
  private double rate;
  private double torque;

  public PhoenixRoller(PhoenixJointMotor motor, double inertia) {
    this.motor = motor;
    this.inertia = inertia;
  }

  public void readOutputs(double volts) {
    torque = motor.torque(volts);
  }

  public double advance(double seconds, boolean blocked) {
    if (blocked) rate = 0;
    else {
      double change = torque / inertia * seconds;
      angle += (rate + .5 * change) * seconds;
      rate += change;
    }
    motor.write(angle, rate, seconds);
    return angle;
  }
}
