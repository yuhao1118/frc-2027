// 验证 DriverIOGamepad 只读手柄轴、按钮与连接，联盟不在 IO 边界记录。
// 用官方 DriverStationSim 驱动 HAL 手柄数据，不依赖真实 HID。
package frc.robot.controls;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.controls.DriverIO.DriverIOInputs;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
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
    // 0-3 号轴位全开使手柄视为已连接且四轴可读（位掩码，非数量）；按钮位全开。
    DriverStationSim.setJoystickAxesAvailable(PORT, 0b1111);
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
  void readsButtonsAndDpad() {
    var io = new DriverIOGamepad(PORT);
    var inputs = new DriverIOInputs();
    setButton(9, true); // left bumper -> robotRelative
    setButton(10, true); // right bumper -> slow
    setButton(1, true); // face right -> lateralAlign
    setButton(0, true); // face down -> xLock
    setButton(11, true); // dpad up
    notifyDs();
    io.updateInputs(inputs);
    assertTrue(inputs.robotRelative);
    assertTrue(inputs.slow);
    assertTrue(inputs.xLock);
    assertTrue(inputs.lateralAlign);
    assertTrue(inputs.dpadUp);
    assertFalse(inputs.dpadDown);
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

  @Test
  void previousLogsDefaultToNoLateralAssistAndNewLogsRoundTrip() {
    var inputs = new DriverIOInputsAutoLogged();
    var table = new LogTable(0);
    inputs.fromLog(table);
    assertFalse(inputs.lateralAlign);
    inputs.lateralAlign = true;
    inputs.toLog(table);
    var restored = new DriverIOInputsAutoLogged();
    restored.fromLog(table);
    assertTrue(restored.lateralAlign);
  }

  @Test
  void sameButtonsHaveOnlyOneMeaningForEachLayout() {
    for (int i : new int[] {0, 1, 2, 3, 9, 10, 11}) setButton(i, true);
    notifyDs();
    var normal = new DriverIOInputs();
    new DriverIOGamepad(PORT).updateInputs(normal);
    var game = new DriverIOInputs();
    new DriverIOGamepad(PORT, true).updateInputs(game);
    assertTrue(
        normal.xLock
            && normal.slow
            && normal.holdHeading
            && normal.robotRelative
            && normal.alignPose
            && normal.lateralAlign);
    assertFalse(normal.a || normal.b || normal.x || normal.y || normal.rb);
    assertTrue(game.a && game.b && game.x && game.y && game.rb && game.slow);
    assertFalse(
        game.xLock
            || game.holdHeading
            || game.robotRelative
            || game.alignPose
            || game.lateralAlign);
  }
}
