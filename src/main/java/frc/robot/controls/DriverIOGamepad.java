// 将 WPILib Gamepad 和驾驶站状态复制到驾驶输入快照。
// 驾驶整形、坐标转换与命令选择由上层完成。
package frc.robot.controls;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;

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
    inputs.robotRelative = gamepad.getLeftBumperButton();
    inputs.slow = gamepad.getRightBumperButton();
    inputs.xLock = gamepad.getFaceDownButton();
    inputs.resetForward = gamepad.getStartButton();
    inputs.holdHeading = gamepad.getFaceUpButton();
    inputs.alignPose = gamepad.getFaceLeftButton();
    inputs.dpadUp = gamepad.getDpadUpButton();
    inputs.dpadDown = gamepad.getDpadDownButton();
    if (RobotState.isDisabled()) {
      var alliance = MatchState.getAlliance();
      inputs.allianceKnown = alliance.isPresent();
      alliance.ifPresent(a -> inputs.redAlliance = a == Alliance.RED);
    }
  }
}
