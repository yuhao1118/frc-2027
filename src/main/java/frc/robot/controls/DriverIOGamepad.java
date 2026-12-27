// 将 WPILib Gamepad 的轴、按钮与连接状态复制到驾驶输入快照。
// 联盟不在 IO 边界记录：由 RobotContainer 统一入口读框架 DriverStation。
// 驾驶整形、坐标转换与命令选择由上层完成。
package frc.robot.controls;

import org.wpilib.driverstation.Gamepad;

public final class DriverIOGamepad implements DriverIO {
  private final Gamepad gamepad;

  public DriverIOGamepad(int port) {
    gamepad = new Gamepad(port);

    // 轴值原样记录，8% 死区统一由 DriveCommands 处理。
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

    // 沿用日志里的 LB 和 Start 键名。两键均不改变驾驶方向。
    inputs.robotRelative = gamepad.getLeftBumperButton();
    inputs.slow = gamepad.getRightBumperButton();
    inputs.xLock = gamepad.getFaceDownButton();
    inputs.resetForward = gamepad.getStartButton();
    inputs.pathfind = gamepad.getBackButton();
    inputs.holdHeading = gamepad.getFaceUpButton();
    inputs.alignPose = gamepad.getFaceLeftButton();
    inputs.lateralAlign = gamepad.getFaceRightButton();
    inputs.dpadUp = gamepad.getDpadUpButton();
    inputs.dpadDown = gamepad.getDpadDownButton();
  }
}
