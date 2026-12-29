// 在独立的 2026 桌面项目用 -ea 运行，示范在两个端口同时操作 Xbox 和 PS5。
// 只与 common 和 2026 适配一起编译，直接从 WPILib 读回输入。
package sim;

import static sim.GamepadState.Button.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.PS5Controller;
import edu.wpi.first.wpilibj.XboxController;
import sim.GamepadState.Dpad;
import sim.SimDriver.Mode;
import sim.SimDriver.Station;

public class DriveExample {
  public static void main(String[] args) {
    if (!DriveExample.class.desiredAssertionStatus()) {
      throw new IllegalStateException("请加 -ea");
    }
    if (!HAL.initialize(500, 0)) {
      throw new IllegalStateException();
    }

    var ds = new SimDriver2026();

    try {
      drive(ds);
    } finally {
      ds.detach();
      DriverStation.refreshData();
      assert !DriverStation.isDSAttached();
      HAL.shutdown();
    }

    System.out.println("2026.2.1 Xbox and PS5 inputs passed");
  }

  private static void drive(SimDriver ds) {
    try {
      ds.select(Station.BLUE, Mode.UTILITY, "");
      throw new AssertionError("2026 不应接受 Utility");
    } catch (IllegalArgumentException expected) {
      assert expected.getMessage().contains("Utility");
      assert !DriverStation.isEnabled();
    }

    var driver = new XboxController(0);
    var operator = new PS5Controller(1);
    var xbox = GamepadState.xbox();
    var ps5 = GamepadState.ps5();

    ds.select(Station.BLUE, Mode.TELEOP, "");
    ds.pad(0, xbox);
    ds.pad(1, ps5);
    ds.send(false);
    assert DriverStation.isDSAttached() && !DriverStation.isEnabled();
    assert DriverStation.getJoystickIsXbox(0) && !DriverStation.getJoystickIsXbox(1);

    ds.pad(
        0,
        xbox.leftStick(0.25, -0.5)
            .rightStick(0.75, -1)
            .triggers(0.25, 0.75)
            .press(FACE_RIGHT, LEFT_BUMPER, RIGHT_STICK, START)
            .dpad(Dpad.UP_RIGHT));
    ds.pad(
        1,
        ps5.leftStick(-0.25, 0.5)
            .rightStick(-0.75, 1)
            .triggers(0, 0.5)
            .press(FACE_DOWN, RIGHT_BUMPER, LEFT_STICK, BACK, GUIDE, TOUCHPAD)
            .dpad(Dpad.LEFT));
    ds.send(true);
    assert DriverStation.isTeleopEnabled() && driver.isConnected() && operator.isConnected();
    assert driver.getLeftX() == 0.25 && driver.getLeftY() == -0.5;
    assert driver.getRightX() == 0.75 && driver.getRightY() == -1;
    assert driver.getLeftTriggerAxis() == 0.25 && driver.getRightTriggerAxis() == 0.75;
    assert driver.getBButton() && driver.getLeftBumperButton() && driver.getRightStickButton();
    assert driver.getStartButton() && driver.getPOV() == 45 && !driver.getAButton();
    assert operator.getLeftX() == -0.25 && operator.getLeftY() == 0.5;
    assert operator.getRightX() == -0.75 && operator.getRightY() == 1;
    assert !operator.getL2Button() && operator.getR2Button() && operator.getR2Axis() == 0.5;
    assert operator.getCrossButton() && operator.getR1Button() && operator.getL3Button();
    assert operator.getCreateButton() && operator.getPSButton() && operator.getTouchpadButton();
    assert operator.getPOV() == 270 && !operator.getCircleButton();

    ds.pad(0, GamepadState.UNPLUGGED);
    ds.send(true);
    assert !driver.isConnected() && operator.getCrossButton();
    ds.pad(0, xbox);
    ds.pad(1, ps5);
    ds.send(false);
    assert driver.isConnected() && !driver.getBButton() && driver.getLeftY() == 0;
    assert driver.getPOV() == -1 && operator.getPOV() == -1;
    assert !operator.getTouchpadButton() && !operator.getR2Button() && operator.getR2Axis() == 0;
  }
}
