// 定义可记录的驾驶站输入，包括摇杆、按钮与连接状态。
// 联盟不在此记录：由容器统一入口读框架 DriverStation，AdvantageKit 负责其日志与回放。
// 真实输入与回放共享此边界，不直接输出机构控制。
package frc.robot.controls;

import org.littletonrobotics.junction.AutoLog;

/** 驾驶站读取是 IO 边界，只读手柄轴/按钮/连接。 */
public interface DriverIO {
  @AutoLog
  class DriverIOInputs {
    public boolean connected;
    public double forward;
    public double left;
    public double turn;

    /** 历史日志键。仅记录 LB 原始状态。 */
    public boolean robotRelative;

    public boolean slow;
    public boolean xLock;

    /** 历史日志键。仅记录 Start 原始状态。 */
    public boolean resetForward;

    public boolean pathfind;
    public boolean holdHeading;
    public boolean alignPose;
    public boolean lateralAlign;
    public boolean dpadUp;
    public boolean dpadDown;
  }

  default void updateInputs(DriverIOInputs inputs) {}
}
