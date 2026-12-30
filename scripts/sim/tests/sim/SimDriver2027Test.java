// 直接从 WPILib 驾驶站读取手柄状态，验证按住、松开、断连和不同端口。
// 这些测试只初始化桌面 HAL，不启用生产 Robot 或真实设备。
package sim;

import static org.junit.jupiter.api.Assertions.*;
import static sim.GamepadState.*;
import static sim.GamepadState.Button.*;

import java.util.Arrays;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.DualSenseController;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.GenericHID.HIDType;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.XboxController;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.DriverStationJNI;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import sim.SimDriver.Mode;
import sim.SimDriver.Station;

class SimDriver2027Test {
  private SimDriver2027 driver;

  @BeforeEach
  void prepare() {
    assertTrue(HAL.initialize());
    DriverStationSim.resetData();
    DriverStationJNI.setOpModeOptions(
        new OpModeOption[] {
          option(RobotMode.TELEOPERATED, "Drive"), option(RobotMode.UTILITY, "Calibrate")
        });
    RobotState.observeUserProgramStarting();
    driver = new SimDriver2027();
  }

  private static OpModeOption option(RobotMode mode, String name) {
    return new OpModeOption(OpModeOption.makeId(mode, name.hashCode()), name, "", "", 0, 0);
  }

  @AfterEach
  void reset() {
    driver.detach();
    DriverStationBackend.refreshData();
    DriverStationJNI.setOpModeOptions(new OpModeOption[0]);
    DriverStationSim.resetData();
  }

  @Test
  void newPacketBecomesVisibleAtNextRobotRefresh() {
    driver.select(Station.BLUE, Mode.TELEOP, "Drive");
    driver.pad(0, xbox());
    driver.send(false);
    DriverStationBackend.refreshData();
    var pad = new XboxController(0);

    driver.pad(0, xbox().press(FACE_DOWN));
    driver.send(true);

    assertFalse(RobotState.isEnabled());
    assertFalse(pad.getAButton());

    DriverStationBackend.refreshData();
    assertTrue(RobotState.isTeleopEnabled());
    assertTrue(pad.getAButton());

    driver.pad(0, xbox());
    driver.send(false);

    assertTrue(RobotState.isEnabled());
    assertTrue(pad.getAButton());

    DriverStationBackend.refreshData();
    assertTrue(RobotState.isDisabled());
    assertFalse(pad.getAButton());
  }

  // 独立测试没有机器人主循环，显式模拟下一轮开始时的刷新。
  private void sendAndRefresh(boolean enabled) {
    driver.send(enabled);
    DriverStationBackend.refreshData();
  }

  @Test
  void readsXboxAndDualSenseInOnePacket() {
    driver.select(Station.BLUE, Mode.TELEOP, "Drive");
    driver.pad(0, xbox());
    driver.pad(1, ps5());
    sendAndRefresh(false);

    var first = new XboxController(0);
    var second = new DualSenseController(1);
    var generic = new Gamepad(1);

    assertEquals(AllianceStationID.BLUE_1, DriverStationSim.getAllianceStationId());
    assertEquals(HIDType.XBOX_ONE, first.getHID().getGamepadType());
    assertEquals(HIDType.PS5, generic.getGamepadType());

    var forward = xbox().leftStick(0.25, -0.5).rightStick(0.75, -1).triggers(0.5, 1);
    driver.pad(0, forward.press(FACE_RIGHT, LEFT_BUMPER, RIGHT_STICK, START, GUIDE));
    driver.pad(
        1,
        ps5()
            .triggers(1, 0)
            .press(FACE_DOWN, RIGHT_BUMPER, LEFT_STICK, BACK, GUIDE, TOUCHPAD, MICROPHONE));
    sendAndRefresh(true);

    assertEquals(0.25, first.getAxis(XboxController.Axis.LEFT_X));
    assertEquals(-0.5, first.getAxis(XboxController.Axis.LEFT_Y));
    assertEquals(0.75, first.getAxis(XboxController.Axis.RIGHT_X));
    assertEquals(-1, first.getAxis(XboxController.Axis.RIGHT_Y));
    assertEquals(0.5, first.getAxis(XboxController.Axis.LEFT_TRIGGER));
    assertEquals(1, first.getAxis(XboxController.Axis.RIGHT_TRIGGER));
    assertTrue(first.getBButton() && first.getLeftBumperButton() && first.getRightStickButton());
    assertTrue(first.getMenuButton() && first.getXboxButton() && !first.getAButton());

    assertTrue(second.getCrossButton() && second.getR1Button() && second.getL3Button());
    assertTrue(second.getCreateButton() && second.getPSButton() && !second.getCircleButton());
    assertTrue(second.getTouchpadButton() && second.getMicrophoneButton());
    assertTrue(generic.getFaceDownButton() && generic.getTouchpadButton());
    assertEquals(1, second.getL2());
    assertEquals(0, second.getR2());

    driver.pad(0, forward);
    driver.pad(1, ps5().press(FACE_LEFT, FACE_UP, FACE_RIGHT, LEFT_BUMPER, RIGHT_STICK, START));
    sendAndRefresh(true);

    assertFalse(first.getBButton());
    assertEquals(-0.5, first.getAxis(XboxController.Axis.LEFT_Y));
    assertTrue(second.getSquareButton() && second.getTriangleButton() && second.getCircleButton());
    assertTrue(second.getL1Button() && second.getR3Button() && second.getOptionsButton());
    assertFalse(
        second.getCrossButton() || second.getTouchpadButton() || second.getMicrophoneButton());
    assertEquals(0, generic.getLeftTrigger());
  }

  @Test
  void independentDisconnectAndModelChangeClearOldState() {
    driver.select(Station.BLUE, Mode.TELEOP, "Drive");
    var first = new Gamepad(0);
    var second = new Gamepad(1);

    driver.pad(0, ps5().press(TOUCHPAD, MICROPHONE).rightStick(-1, 1));
    driver.pad(1, ps5().press(FACE_LEFT));
    sendAndRefresh(false);
    assertTrue(first.getTouchpadButton() && second.getFaceLeftButton());

    driver.pad(0, UNPLUGGED);
    sendAndRefresh(true);

    assertFalse(first.isConnected());
    assertTrue(second.isConnected() && second.getFaceLeftButton());

    driver.pad(0, ps5());
    sendAndRefresh(true);

    assertTrue(first.isConnected());
    assertFalse(first.getTouchpadButton() || first.getMisc1Button());
    assertEquals(0, first.getRightY());

    driver.pad(0, xbox().press(FACE_UP));
    driver.pad(1, xbox());
    sendAndRefresh(true);

    assertEquals(HIDType.XBOX_ONE, first.getGamepadType());
    assertTrue(first.getFaceUpButton());
    assertFalse(second.getFaceLeftButton());

    driver.detach();
    DriverStationBackend.refreshData();
    assertFalse(first.isConnected() || second.isConnected() || DriverStationSim.getDsAttached());
  }

  @Test
  void sendsEightDpadDirectionsAndRelease() {
    driver.select(Station.BLUE, Mode.TELEOP, "Drive");
    var pad = new Gamepad(0);

    for (Dpad direction : Dpad.values()) {
      driver.pad(0, xbox().dpad(direction));
      sendAndRefresh(false);

      String keys = "";

      if (pad.getDpadUpButton()) {
        keys += "UP";
      }

      if (pad.getDpadDownButton()) {
        keys += "DOWN";
      }

      if (pad.getDpadLeftButton()) {
        keys += "LEFT";
      }

      if (pad.getDpadRightButton()) {
        keys += "RIGHT";
      }

      if (keys.isEmpty()) {
        keys = "CENTER";
      }

      assertEquals(direction.name().replace("_", ""), keys);
    }

    driver.pad(0, xbox());
    sendAndRefresh(false);
    assertFalse(pad.getDpadUpButton() || pad.getDpadLeftButton());
  }

  @Test
  void allianceIsNotDefaulted() {
    driver.select(Station.RED, Mode.TELEOP, "Drive");
    sendAndRefresh(false);
    assertEquals(AllianceStationID.RED_1, DriverStationSim.getAllianceStationId());

    driver.select(Station.UNKNOWN, Mode.TELEOP, "Drive");
    sendAndRefresh(false);
    assertEquals(AllianceStationID.UNKNOWN, DriverStationSim.getAllianceStationId());
  }

  @Test
  void utilityAndAutoWithTheSameNameHaveIndependentIds() {
    DriverStationJNI.setOpModeOptions(
        new OpModeOption[] {
          option(RobotMode.UTILITY, "Calibrate"), option(RobotMode.AUTONOMOUS, "Calibrate")
        });

    driver.select(Station.BLUE, Mode.AUTO, "Calibrate");
    sendAndRefresh(false);
    long autoId = DriverStationSim.getOpMode();

    driver.select(Station.BLUE, Mode.UTILITY, "Calibrate");
    sendAndRefresh(true);

    assertEquals(RobotMode.UTILITY, DriverStationSim.getRobotMode());
    assertNotEquals(autoId, DriverStationSim.getOpMode());

    sendAndRefresh(false);
    assertThrows(
        IllegalArgumentException.class, () -> driver.select(Station.BLUE, Mode.UTILITY, "missing"));
    assertThrows(IllegalStateException.class, () -> driver.send(true));
  }

  @Test
  void noEnabledPacketForClearedStaleOrUnknownSelection() {
    for (long id :
        new long[] {0, OpModeOption.makeId(RobotMode.AUTONOMOUS, "Calibrate".hashCode()), 123456}) {
      driver.select(Station.BLUE, Mode.UTILITY, "Calibrate");
      sendAndRefresh(false);
      DriverStationSim.setOpMode(id);

      assertThrows(IllegalStateException.class, () -> driver.send(true));
      assertFalse(DriverStationSim.getEnabled());
    }
  }

  @Test
  void rejectsInvalidSelectionsAndPorts() {
    assertThrows(
        IllegalArgumentException.class, () -> driver.select(Station.BLUE, Mode.AUTO, "Drive"));
    assertThrows(
        IllegalArgumentException.class,
        () -> driver.select(Station.BLUE, Mode.TELEOP, "Calibrate"));
    assertThrows(
        IllegalArgumentException.class, () -> driver.select(Station.BLUE, Mode.TELEOP, "missing"));

    assertThrows(IllegalArgumentException.class, () -> driver.pad(6, xbox()));
    assertThrows(IllegalArgumentException.class, () -> xbox().leftStick(Double.NaN, 0));
    assertThrows(IllegalArgumentException.class, () -> ps5().rightStick(0, 1.2));
    assertThrows(IllegalArgumentException.class, () -> ps5().triggers(-0.01, 0));
    assertThrows(IllegalArgumentException.class, () -> xbox().triggers(0, Double.NaN));
    assertThrows(IllegalArgumentException.class, () -> xbox().press(TOUCHPAD));
    assertThrows(IllegalStateException.class, () -> UNPLUGGED.press(FACE_DOWN));

    var option =
        Arrays.stream(DriverStationSim.getOpModeOptions())
            .filter(o -> o.name.equals("Drive"))
            .findFirst()
            .orElseThrow();
    DriverStationJNI.setOpModeOptions(new OpModeOption[] {option, option});

    assertThrows(
        IllegalArgumentException.class,
        () -> driver.select(Station.BLUE, Mode.TELEOP, option.name));
    assertThrows(IllegalStateException.class, () -> driver.send(true));
    assertFalse(DriverStationSim.getEnabled());
  }
}
