// 堵转复位：朝限位方向开环输出，顶住后把限位处记为已知位置。用这种方式复位的机构，IO 接口继承本接口。
package frc.robot.lib.hardware.io;

/** 堵转复位：IO 每个周期推进复位，在输入里报告 initialized 和 resetTimedOut。 */
public interface LimitReset {
  /** 每个周期调用一次，直到输入里的 initialized 为真。 */
  void reset();
}
