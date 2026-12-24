// 每周期读取并记录手柄快照，提供驾驶请求及按钮语义。
// 联盟与时间同属框架全局状态：经容器统一入口注入，不在输入层复制记录。
package frc.robot.controls;

import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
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

  enum Assist {
    NONE,
    HEADING,
    LATERAL,
    POSE,
    PATHFIND
  }

  private Assist active = Assist.NONE;
  private boolean waitForRelease;
  private boolean pathfindEnabled;
  private final DriverIO io;
  // 联盟取自框架 DriverStation（容器统一入口），与系统时钟同类全局状态。
  private final Supplier<Optional<Alliance>> alliance;
  private final DriverIOInputsAutoLogged inputs = new DriverIOInputsAutoLogged();
  private Rotation2d headingOffset = Rotation2d.ZERO;

  public DriverControls(DriverIO io, Supplier<Optional<Alliance>> alliance) {
    this.io = io;
    this.alliance = alliance;
  }

  public void update() {
    io.updateInputs(inputs);
    // 记录本周期手柄快照，回放由 Logger 恢复。
    Logger.processInputs("Driver", inputs);
    updateAssist();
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

  /** 从已记录的按键快照只仲裁一次。高优先级退出时，低优先级必须重新按。 */
  private void updateAssist() {
    if (!inputs.connected || (!RobotState.isTeleopEnabled() && assistHeld())) {
      suppressAssist();
      return;
    }
    if (!assistHeld()) {
      active = Assist.NONE;
      waitForRelease = false;
      return;
    }
    if (inputs.xLock || waitForRelease) {
      suppressAssist();
      return;
    }
    // Back 与旧辅助不互相抢占，冲突后必须全部松开。原有三个辅助之间仍按原优先级。
    if (pathfindHeld()) {
      if (alignmentHeld()) suppressAssist();
      else active = Assist.PATHFIND;
    } else if (active == Assist.PATHFIND) {
      suppressAssist();
    } else if (inputs.alignPose) {
      active = Assist.POSE;
    } else if (active == Assist.POSE) {
      suppressAssist();
    } else if (inputs.lateralAlign) {
      active = Assist.LATERAL;
    } else if (active == Assist.LATERAL) {
      suppressAssist();
    } else {
      active = Assist.HEADING;
    }
  }

  void enablePathfind() {
    pathfindEnabled = true;
  }

  public boolean pathfindHeld() {
    return pathfindEnabled && inputs.pathfind;
  }

  public void suppressAssist() {
    waitForRelease = true;
    active = Assist.NONE;
  }

  boolean assistHeld() {
    return pathfindHeld() || alignmentHeld();
  }

  public boolean alignmentHeld() {
    return inputs.alignPose || inputs.lateralAlign || inputs.holdHeading;
  }

  Assist assist() {
    return active;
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

  /** 任何真实转向输入或明显平移都视为接管；断连视为无输入而不是接管。 */
  public boolean manualOverride() {
    return manualOverride(inputs.turn, Math.hypot(inputs.forward, inputs.left));
  }

  /** 沿线辅助传入横向投影，完整接管传入平移合量。 */
  public static boolean manualOverride(double turn, double translation) {
    return Math.abs(turn) > .15 || Math.abs(translation) > .25;
  }

  public void resetForward(Rotation2d robotHeading) {
    headingOffset = robotHeading.minus(allianceForward());
  }

  private Rotation2d forwardDirection() {
    return allianceForward().plus(headingOffset);
  }

  // 红方驾驶员前方朝 -X；未知联盟用零角数学基准，不把未知报告为蓝方。
  private Rotation2d allianceForward() {
    var known = alliance.get();
    if (known.isPresent() && known.get() == Alliance.RED) {
      return Rotation2d.PI;
    }
    return Rotation2d.ZERO;
  }
}
