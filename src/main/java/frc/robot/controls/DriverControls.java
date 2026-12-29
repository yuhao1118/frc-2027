// 每周期读取并记录手柄快照，提供驾驶请求及按钮语义。
// 联盟与时间同属框架全局状态：经容器统一入口注入，不在输入层复制记录。
package frc.robot.controls;

import frc.robot.subsystems.drive.DriveConfig.DriveModel;
import frc.robot.superstructure.GameContext.Intent;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

/** 每个按钮循环周期一份可记录快照。这是输入状态，不是执行机构子系统。 */
public final class DriverControls {
  public record DriveRequest(
      boolean connected,
      double forward,
      double left,
      double turn,
      boolean slow,
      Rotation2d forwardDirection) {
    // 接管看原始输入在目标横轴上的投影，不能受死区、平方曲线或慢速档影响。
    public boolean lateralOverride(Rotation2d axis) {
      double norm = Math.max(1, Math.hypot(forward, left));
      var raw = new ChassisVelocities(forward / norm, left / norm, 0);
      double lateral = raw.toRobotRelative(axis.minus(forwardDirection)).vy;

      return manualOverride(turn, lateral);
    }

    public double speedScale() {
      if (slow) {
        return .25;
      }

      return 1;
    }

    /** 把驾驶员视角的摇杆转换到指定的车头或目标轴坐标系。 */
    public ChassisVelocities velocityIn(DriveModel model, Rotation2d heading) {
      // 死区和平方曲线只作用于摇杆合量。两轴共用缩放比例，斜推时方向才不会偏。
      double magnitude = Math.hypot(forward, left);
      double shaped = MathUtil.applyDeadband(Math.min(magnitude, 1), .08);
      double scale = speedScale();
      double speed = shaped * shaped * model.maxVelocity() * scale;
      double vx = 0;
      double vy = 0;

      if (magnitude > 0) {
        vx = forward / magnitude * speed;
        vy = left / magnitude * speed;
      }

      double rotation = MathUtil.applyDeadband(Math.clamp(turn, -1, 1), .08);
      double omega = Math.copySign(rotation * rotation, rotation) * model.maxOmega() * scale;
      var velocity = new ChassisVelocities(vx, vy, omega);
      return velocity.toRobotRelative(heading.minus(forwardDirection));
    }
  }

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
  private boolean alignmentEnabled;
  private final DriverIO io;

  // 联盟取自框架 DriverStation（容器统一入口），与系统时钟同类全局状态。
  private final Supplier<Optional<Alliance>> alliance;
  private final DriverIOInputsAutoLogged inputs = new DriverIOInputsAutoLogged();

  public DriverControls(DriverIO io, Supplier<Optional<Alliance>> alliance) {
    this.io = io;
    this.alliance = alliance;
  }

  public void update() {
    io.updateInputs(inputs);

    // 记录本周期手柄快照，回放由 Logger 恢复。
    Logger.processInputs("Driver", inputs);
    updateAssist();
    Logger.recordOutput("Driver/ForwardDirection", allianceForward());
  }

  public DriveRequest driveRequest() {
    return new DriveRequest(
        inputs.connected, inputs.forward, inputs.left, inputs.turn, inputs.slow, allianceForward());
  }

  public boolean connected() {
    return inputs.connected;
  }

  public boolean xLock() {
    return inputs.xLock;
  }

  /** 从已记录的按键快照只仲裁一次。高优先级退出时，低优先级必须重新按。 */
  private void updateAssist() {
    if (!inputs.connected) {
      suppressAssist();
      return;
    }

    if (!assistHeld()) {
      active = Assist.NONE;
      waitForRelease = false;
      return;
    }

    if (!RobotState.isTeleopEnabled() || inputs.xLock || waitForRelease) {
      suppressAssist();
      return;
    }

    // Back 与其他辅助冲突，或松开 Back 后仍按着其他辅助，都要等全部松开。
    if (pathfindHeld() || active == Assist.PATHFIND) {
      if (alignmentHeld()) {
        suppressAssist();
        return;
      }

      active = Assist.PATHFIND;
      return;
    }

    // 优先级从高到低。松开高优先级按键，不能自动接续低优先级动作。
    if (alignPose()) {
      active = Assist.POSE;
      return;
    }
    if (active == Assist.POSE) {
      suppressAssist();
      return;
    }
    if (lateralAlign()) {
      active = Assist.LATERAL;
      return;
    }
    if (active == Assist.LATERAL) {
      suppressAssist();
      return;
    }

    active = Assist.HEADING;
  }

  void enableAlignment() {
    alignmentEnabled = true;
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
    return alignPose() || lateralAlign() || inputs.holdHeading;
  }

  Assist assist() {
    return active;
  }

  private boolean alignPose() {
    return alignmentEnabled && inputs.alignPose;
  }

  private boolean lateralAlign() {
    return alignmentEnabled && inputs.lateralAlign;
  }

  public boolean dpadUp() {
    return inputs.dpadUp;
  }

  public boolean dpadDown() {
    return inputs.dpadDown;
  }

  public boolean dpadLeft() {
    return inputs.dpadLeft;
  }

  public boolean dpadRight() {
    return inputs.dpadRight;
  }

  /** 任何真实转向输入或明显平移都视为接管；断连视为无输入而不是接管。 */
  public boolean manualOverride() {
    return manualOverride(inputs.turn, Math.hypot(inputs.forward, inputs.left));
  }

  /** 沿线辅助传入横向投影，完整接管传入平移合量。 */
  private static boolean manualOverride(double turn, double translation) {
    return Math.abs(turn) > .15 || Math.abs(translation) > .25;
  }

  // 红方驾驶员前方朝 -X；未知联盟用零角数学基准，不把未知报告为蓝方。
  private Rotation2d allianceForward() {
    var known = alliance.get();

    if (known.isPresent() && known.get() == Alliance.RED) {
      return Rotation2d.PI;
    }

    return Rotation2d.ZERO;
  }

  /** 复用本拍快照。A、Y 在两种操作模式下对应不同动作，由当前流程查询自己的意图。 */
  public boolean requested(Intent intent) {
    return switch (intent) {
      case GROUND_PICKUP -> inputs.rt;
      case ARM_SOURCE, REMOVE_ALGAE -> inputs.a;
      case INTAKE_SOURCE, REEF_PICKUP -> inputs.y;
      case PREPARE_SCORE -> inputs.lt;
      case CONFIRM_SCORE -> inputs.rb;
      case RETRACT -> inputs.b;
      case CHANGE_SIDE -> inputs.back;
      case TOGGLE_MODE -> inputs.x;
    };
  }
}
