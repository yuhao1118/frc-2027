// 验证 DriverIOGamepad 只读手柄轴、按钮与连接，联盟不在 IO 边界记录。
// 用官方 DriverStationSim 驱动 HAL 手柄数据，不依赖真实 HID。
package frc.robot.controls;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.controls.DriverIO.DriverIOInputs;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** 手柄轴/按钮/连接由 DriverIOGamepad 读取；联盟由容器统一入口读框架 DriverStation。 */
class DriverIOGamepadTest {
  private static final int PORT = 0;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void setUp() {
    SimHooks.pauseTiming();
    attachDs();
    // 六个轴位全开使手柄视为已连接且摇杆、触发键可读（位掩码，非数量）；按钮位全开。
    DriverStationSim.setJoystickAxesAvailable(PORT, 0b111111);
    DriverStationSim.setJoystickButtonsAvailable(PORT, 0xFFFFFFFFFFFFFFFFL);
    clearJoystick();
    notifyDs();
  }

  @AfterEach
  void cleanUp() {
    DriverStationSim.setJoystickAxesAvailable(PORT, 0);
    DriverStationSim.setJoystickButtonsAvailable(PORT, 0);
    DriverStationSim.setDsAttached(false);
    SimHooks.resumeTiming();
  }

  @Test
  void readsAxesAndInvertsToDriverFrame() {
    var io = new DriverIOGamepad(PORT);
    var inputs = new DriverIOInputs();
    setAxis(1, -0.5); // leftY
    setAxis(0, -0.25); // leftX
    setAxis(2, 0.75); // rightX
    notifyDs();
    io.updateInputs(inputs);
    assertTrue(inputs.connected);
    // 驾驶前方/左/转向按驾驶员坐标系取反。
    assertEquals(0.5, inputs.forward, 1e-9); // -getLeftY
    assertEquals(0.25, inputs.left, 1e-9); // -getLeftX
    assertEquals(-0.75, inputs.turn, 1e-9); // -getRightX
  }

  @Test
  void readsDrivingAndMechanismButtons() {
    var io = new DriverIOGamepad(PORT);
    var inputs = new DriverIOInputs();
    // 驾驶：LB 慢速，L3 锁轮，Start 重置前方；车体坐标切换不设按键。
    press(Gamepad.Button.LEFT_BUMPER);
    press(Gamepad.Button.LEFT_STICK);
    press(Gamepad.Button.START);
    // 机构与请求：RB、A、B、X、Y、Back 和方向键上。
    press(Gamepad.Button.RIGHT_BUMPER);
    press(Gamepad.Button.FACE_DOWN);
    press(Gamepad.Button.FACE_RIGHT);
    press(Gamepad.Button.FACE_LEFT);
    press(Gamepad.Button.FACE_UP);
    press(Gamepad.Button.BACK);
    press(Gamepad.Button.DPAD_UP);
    // LT、RT 是模拟触发键，超过阈值视为按下。
    setAxis(Gamepad.Axis.LEFT_TRIGGER.value, 1.0);
    setAxis(Gamepad.Axis.RIGHT_TRIGGER.value, 1.0);
    notifyDs();
    io.updateInputs(inputs);
    assertTrue(inputs.slow);
    assertTrue(inputs.xLock);
    assertTrue(inputs.resetForward);
    assertFalse(inputs.robotRelative);
    assertTrue(inputs.lt);
    assertTrue(inputs.rb);
    assertTrue(inputs.rt);
    assertTrue(inputs.a);
    assertTrue(inputs.b);
    assertTrue(inputs.x);
    assertTrue(inputs.y);
    assertTrue(inputs.back);
    assertTrue(inputs.dpadUp);
    assertFalse(inputs.dpadDown);
    assertFalse(inputs.dpadLeft);
    assertFalse(inputs.dpadRight);
  }

  @Test
  void disconnectedWhenNoAxesOrButtonsAvailable() {
    DriverStationSim.setJoystickAxesAvailable(PORT, 0);
    DriverStationSim.setJoystickButtonsAvailable(PORT, 0);
    notifyDs();
    var io = new DriverIOGamepad(PORT);
    var inputs = new DriverIOInputs();
    io.updateInputs(inputs);
    assertFalse(inputs.connected);
  }

  private static void attachDs() {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(false);
  }

  private static void notifyDs() {
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  private static void press(Gamepad.Button button) {
    setButton(button.value, true);
  }

  private static void setAxis(int axis, double value) {
    DriverStationSim.setJoystickAxis(PORT, axis, value);
  }

  private static void setButton(int button, boolean value) {
    DriverStationSim.setJoystickButton(PORT, button, value);
  }

  private static void clearJoystick() {
    for (int a = 0; a < 4; a++) {
      DriverStationSim.setJoystickAxis(PORT, a, 0.0);
    }
    for (int b = 0; b < 16; b++) {
      DriverStationSim.setJoystickButton(PORT, b, false);
    }
  }
}
