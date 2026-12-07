// 每周期读取并记录手柄快照，提供驾驶请求及按钮语义。
// 联盟与时间同属框架全局状态：经容器统一入口注入，不在输入层复制记录。
// 不持 mode/side/scoringLevel（归 Superstructure）；superstructureInputs 返回纯 record。
package frc.robot.controls;
import frc.robot.subsystems.superstructure.SuperstructureInputs;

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

  private final DriverIO io;
  // 联盟取自框架 DriverStation（容器统一入口），与系统时钟同类全局状态。
  private final Supplier<Optional<Alliance>> alliance;
  private final DriverIOInputsAutoLogged inputs = new DriverIOInputsAutoLogged();
  private Rotation2d headingOffset = Rotation2d.ZERO;
  // 上一周期按键状态，用于生成上升沿。
  private boolean prevX;
  private boolean prevBack;
  private boolean prevB;
  // 本周期上升沿缓存（update 中生成，superstructureInputs 重复调用不消费）。
  private boolean xRising;
  private boolean backRising;
  private boolean bRising;

  public DriverControls(DriverIO io, Supplier<Optional<Alliance>> alliance) {
    this.io = io;
    this.alliance = alliance;
  }

  public void update() {
    io.updateInputs(inputs);
    // 记录本周期手柄快照，回放由 Logger 恢复。
    Logger.processInputs("Driver", inputs);
    // 每周期生成并缓存 X/Back/B 上升沿；superstructureInputs 只返回本周期快照，不消费边沿。
    xRising = inputs.x && !prevX;
    backRising = inputs.back && !prevBack;
    bRising = inputs.b && !prevB;
    prevX = inputs.x;
    prevBack = inputs.back;
    prevB = inputs.b;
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

  /** 构造 SuperstructureInputs（纯 record，返回本周期缓存的 X/Back/B 上升沿快照，不消费）。 */
  public SuperstructureInputs superstructureInputs() {
    return new SuperstructureInputs(
        inputs.connected,
        RobotState.isEnabled(),
        inputs.lt,
        inputs.rb,
        inputs.rt,
        inputs.a,
        inputs.b,
        inputs.x,
        inputs.y,
        inputs.back,
        inputs.dpadUp,
        inputs.dpadDown,
        inputs.dpadLeft,
        inputs.dpadRight,
        xRising,
        backRising,
        bRising);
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

  // 红方驾驶员前方朝 -X；未知联盟用零角数学基准，不把未知报告为蓝方。
  private Rotation2d allianceForward() {
    var known = alliance.get();
    if (known.isPresent() && known.get() == Alliance.RED) {
      return Rotation2d.PI;
    }
    return Rotation2d.ZERO;
  }
}
