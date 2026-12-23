// 将实际转矩电流换算为单个机械轴上的扭矩。减速、控制器正向和物理安装各算一次。
// 转子反馈来自同一轴的实测位置和速度，用于驱动轮、转向、卷筒和摆臂。
package org.frcsim.wpilib.phoenix;

import static org.frcsim.wpilib.phoenix.PhoenixSignals.check;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.math.system.DCMotor;

public final class PhoenixJointMotor {
  private final TalonFXSimState motor;
  private final double ratio;
  private final double newtonMetersPerAmp;
  private double previousRps;

  public PhoenixJointMotor(
      TalonFXSimState motor, DCMotor model, double ratio, boolean inverted, boolean clockwise) {
    this.motor = motor;
    this.ratio = ratio;
    motor.Orientation = reference(clockwise);
    // 26.70.0-alpha-2 的 TorqueCurrent 包含控制器 Inverted 和机械 Orientation。
    // 先撤销前者，机械安装只算一次。方向矩阵见 MotorDirectionTest。
    double sign = 1;
    if (inverted) sign = -1;
    newtonMetersPerAmp = model.Kt * ratio * sign;
  }

  public double torque(double volts) {
    check(motor.setSupplyVoltage(volts));
    double amps = motor.getTorqueCurrent();
    check(motor.getLastStatusCode());
    return amps * newtonMetersPerAmp;
  }

  public void write(double radians, double rate, double dt) {
    double speed = rate * ratio / (2 * Math.PI);
    check(motor.setRawRotorPosition(radians * ratio / (2 * Math.PI)));
    check(motor.setRotorVelocity(speed));
    check(motor.setRotorAcceleration((speed - previousRps) / dt));
    previousRps = speed;
  }

  static ChassisReference reference(boolean clockwise) {
    if (clockwise) return ChassisReference.Clockwise_Positive;
    return ChassisReference.CounterClockwise_Positive;
  }
}
