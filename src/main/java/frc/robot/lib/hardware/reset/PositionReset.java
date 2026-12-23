// 机构位置读数的复位：两种复位共用的接口。机构的真实 IO 持有一种复位，每个周期推进，停止输出时中止，
// 并把结果写进输入里的 initialized 和 resetTimedOut。复位需要的设备能力由真实 IO 提供，复位类不依赖厂商。
package frc.robot.lib.hardware.reset;

/** 机构位置读数的复位。 */
public interface PositionReset {
  /** 每个周期调用一次，直到 isInitialized() 为真。 */
  void update();

  /** 停止输出时调用：中止当前的复位，下一次 update() 重新开始。 */
  void cancel();

  /** 位置读数是否可信。 */
  boolean isInitialized();

  /** 复位是否超时。 */
  boolean isTimedOut();

  /** 复位需要的设备能力，用机构自己的单位。由机构的真实 IO 实现。 */
  interface Device {
    /** 开环输出。 */
    void setVoltage(double volts);

    /** 把当前位置写成给定值，返回设备是否接受了这次写入。 */
    boolean setPosition(double position);

    double position();

    double velocity();

    double statorCurrentAmps();
  }
}
