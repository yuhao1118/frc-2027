// 每周期读取并记录手柄快照，提供驾驶请求及按钮语义。
// 驾驶员参考与联盟保持在输入层，可由源日志完整回放。
package frc.robot.controls;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Rotation2d;

/** 每个按钮循环周期一份可记录快照。这是输入状态，不是执行机构子系统。 */
public final class DriverControls {
  public record DriveRequest(
      boolean connected,
      double forward,
      double left,
      double turn,
      boolean robotRelative,
      boolean slow,
      Rotation2d forwardDirection) {}

  private final DriverIO io;
  private final DriverIOInputsAutoLogged inputs = new DriverIOInputsAutoLogged();
  private Rotation2d headingOffset = Rotation2d.ZERO;

  public DriverControls(DriverIO io) {
    this.io = io;
  }

  public void update() {
    io.updateInputs(inputs);
    // 保留上一赛季的日志表/键，让旧录制仍可读。
    Logger.processInputs("Driver", inputs);
    Logger.recordOutput("Driver/ForwardDirection", forwardDirection());
  }

  public DriveRequest driveRequest() {
    return new DriveRequest(
        inputs.connected,
        inputs.forward,
        inputs.left,
        inputs.turn,
        inputs.robotRelative,
        inputs.slow,
        forwardDirection());
  }

  public boolean connected() {
    return inputs.connected;
  }

  public boolean xLock() {
    return inputs.xLock;
  }

  public boolean resetForward() {
    return inputs.resetForward;
  }

  public boolean holdHeading() {
    return inputs.holdHeading;
  }

  public boolean alignPose() {
    return inputs.alignPose;
  }

  public boolean dpadUp() {
    return inputs.dpadUp;
  }

  public boolean dpadDown() {
    return inputs.dpadDown;
  }

  public boolean allianceKnown() {
    return inputs.allianceKnown;
  }

  public boolean redAlliance() {
    return inputs.redAlliance;
  }

  /** 任何真实转向输入或明显平移都视为接管；断连视为无输入而不是接管。 */
  public boolean manualOverride() {
    return Math.abs(inputs.turn) > .15 || Math.hypot(inputs.forward, inputs.left) > .25;
  }

  public void resetForward(Rotation2d robotHeading) {
    headingOffset = robotHeading.minus(allianceForward());
  }

  private Rotation2d forwardDirection() {
    return allianceForward().plus(headingOffset);
  }

  private Rotation2d allianceForward() {
    if (inputs.redAlliance) {
      return Rotation2d.PI;
    }
    return Rotation2d.ZERO;
  }
}
