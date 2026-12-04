// 定义可记录的驾驶站输入，包括摇杆、按钮、连接及联盟状态。
// 真实输入与回放共享此边界，不直接输出机构控制。
package frc.robot.controls;

import org.littletonrobotics.junction.AutoLog;

/** 驾驶站读取是 IO 边界，包括锁定的联盟视角。 */
public interface DriverIO {
  @AutoLog
  class DriverIOInputs {
    public boolean connected;
    public boolean redAlliance;
    public boolean allianceKnown;
    public double forward;
    public double left;
    public double turn;
    public boolean robotRelative;
    public boolean slow;
    public boolean xLock;
    public boolean resetForward;
    public boolean holdHeading;
    public boolean alignPose;
    public boolean dpadUp;
    public boolean dpadDown;
  }

  default void updateInputs(DriverIOInputs inputs) {}
}
