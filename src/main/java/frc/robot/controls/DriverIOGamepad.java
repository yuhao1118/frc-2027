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
    // 摇杆：左摇杆 Y=前后，左摇杆 X=左右（左正），右摇杆 X=转向。
    inputs.forward = -gamepad.getLeftY();
    inputs.left = -gamepad.getLeftX();
    inputs.turn = -gamepad.getRightX();
    // 驾驶：LB=slow，LeftStick(L3)=xLock，robotRelative 固定 false。
    inputs.slow = gamepad.getLeftBumperButton();
    inputs.xLock = gamepad.getLeftStickButton();
    inputs.robotRelative = false;
    inputs.resetForward = gamepad.getStartButton();
    // Dpad。
    inputs.dpadUp = gamepad.getDpadUpButton();
    inputs.dpadDown = gamepad.getDpadDownButton();
    inputs.dpadLeft = gamepad.getDpadLeftButton();
    inputs.dpadRight = gamepad.getDpadRightButton();
    // 机构按钮：LT/RB/RT/A/B/X/Y/Back。LT/RT 是模拟 trigger，超过阈值视为按下。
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
