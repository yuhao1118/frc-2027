// 仿真用的硬限位：机构没有自带限位的 WPILib 模型时，仿真 IO 用它模拟行程两端的硬限位。
package frc.robot.lib.hardware.simulation;

/** 仿真用的硬限位：位置限制在行程内，顶在限位上还朝限位方向运动时速度为 0。 */
public record HardStopSim(double min, double max) {
  /** 位置限制在行程内。 */
  public double clamp(double position) {
    return Math.clamp(position, min, max);
  }

  /** 顶在限位上还朝限位方向运动时速度为 0，设备仿真据此算出堵转电流；其余情况速度不变。 */
  public double stopAtLimit(double position, double velocity) {
    boolean pushingLower = position <= min && velocity < 0;
    boolean pushingUpper = position >= max && velocity > 0;
    if (pushingLower || pushingUpper) {
      return 0.0;
    }
    return velocity;
  }
}
