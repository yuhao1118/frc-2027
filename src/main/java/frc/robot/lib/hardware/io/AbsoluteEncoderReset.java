// 绝对编码器复位：读绝对编码器，把当前位置设成对应位置。用这种方式复位的机构，IO 接口继承本接口。
package frc.robot.lib.hardware.io;

/** 绝对编码器复位：IO 每个周期推进复位，在输入里报告 initialized 和 resetTimedOut。 */
public interface AbsoluteEncoderReset {
  /** 每个周期调用一次，直到输入里的 initialized 为真。 */
  void reset();
}
