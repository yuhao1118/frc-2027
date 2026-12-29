// 将 WPILib Gamepad 的轴、按钮与连接状态复制到驾驶输入快照。
// 联盟不在 IO 边界记录：由 RobotContainer 统一入口读框架 DriverStation。
// 驾驶整形、坐标转换与命令选择由上层完成。
package frc.robot.controls;

import frc.robot.RobotVariant;
import org.wpilib.driverstation.Gamepad;

public final class DriverIOGamepad implements DriverIO {
  private final Gamepad gamepad;
  private final RobotVariant variant;

  public DriverIOGamepad(int port) {
    this(port, RobotVariant.STANDARD);
  }

  DriverIOGamepad(int port, RobotVariant variant) {
    this.variant = variant;
    gamepad = new Gamepad(port);
    // 轴值原样记录，8% 死区统一由 DriveRequest 处理。
    gamepad.setLeftXDeadband(0.0);
    gamepad.setLeftYDeadband(0.0);
    gamepad.setRightXDeadband(0.0);
  }

  @Override
  public void updateInputs(DriverIOInputs inputs) {
    inputs.connected = gamepad.isConnected();
    inputs.forward = -gamepad.getLeftY();
    inputs.left = -gamepad.getLeftX();
    inputs.turn = -gamepad.getRightX();
    inputs.resetForward = gamepad.getStartButton();
    inputs.dpadUp = gamepad.getDpadUpButton();
    inputs.dpadDown = gamepad.getDpadDownButton();

    // 两车在同一场地也使用各自的按键。Back 只会触发寻路或换侧之一。
    if (variant == RobotVariant.STANDARD) {
      inputs.robotRelative = gamepad.getLeftBumperButton();
      inputs.slow = gamepad.getRightBumperButton();
      inputs.xLock = gamepad.getFaceDownButton();
      inputs.pathfind = gamepad.getBackButton();
      inputs.holdHeading = gamepad.getFaceUpButton();
      inputs.alignPose = gamepad.getFaceLeftButton();
      inputs.lateralAlign = gamepad.getFaceRightButton();
      return;
    }

    inputs.slow = gamepad.getLeftBumperButton();
    inputs.xLock = gamepad.getLeftStickButton();
    inputs.dpadLeft = gamepad.getDpadLeftButton();
    inputs.dpadRight = gamepad.getDpadRightButton();

    // 触发键超过半程才算按下，保留原始按键字段供回放。
    inputs.lt = gamepad.getLeftTrigger() > 0.5;
    inputs.rb = gamepad.getRightBumperButton();
    inputs.rt = gamepad.getRightTrigger() > 0.5;
    inputs.a = gamepad.getFaceDownButton();
    inputs.b = gamepad.getFaceRightButton();
    inputs.x = gamepad.getFaceLeftButton();
    inputs.y = gamepad.getFaceUpButton();
    inputs.back = gamepad.getBackButton();
  }
}
