// 验证 DriverIOGamepad 只读手柄轴、按钮与连接，联盟不在 IO 边界记录。
// 用官方 DriverStationSim 驱动 HAL 手柄数据，不依赖真实 HID。
package frc.robot.controls;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.RobotVariant;
import frc.robot.controls.DriverControls.Assist;
import frc.robot.controls.DriverIO.DriverIOInputs;
import frc.robot.superstructure.GameContext.Intent;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.driverstation.Gamepad.Axis;
import org.wpilib.driverstation.Gamepad.Button;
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
    DriverStationSim.setEnabled(false);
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

    clearJoystick();
    setButton(9, true); // LB 原始输入
    setButton(6, true); // Start 原始输入
    setButton(10, true); // right bumper -> slow
    setButton(1, true); // face right -> lateralAlign
    setButton(0, true); // face down -> xLock
    setButton(4, true); // Back / View
    setButton(11, true); // dpad up
    notifyDs();
    io.updateInputs(inputs);

    assertTrue(inputs.robotRelative);
    assertTrue(inputs.resetForward);
    assertTrue(inputs.slow);
    assertTrue(inputs.xLock);
    assertTrue(inputs.lateralAlign);
    assertTrue(inputs.pathfind);
    assertTrue(inputs.dpadUp);
    assertFalse(inputs.dpadDown);
  }

  @Test
  void backWithoutAMatchingMapLeavesDriverAndOtherButtonsAlone() {
    var controls = new DriverControls(new DriverIOGamepad(PORT), Optional::empty);
    setButton(4, true);
    setAxis(1, -.45);
    notifyDs();
    controls.update();

    assertFalse(controls.pathfindHeld());
    assertFalse(controls.assistHeld());
    assertEquals(.45, controls.driveRequest().forward(), 1e-6);
  }

  @Test
  void unavailableAlignmentCannotStealManualHeadingOrBack() {
    DriverStationBackend.observeUserProgramStarting();
    DriverStationSim.setEnabled(true);
    var controls = new DriverControls(new DriverIOGamepad(PORT), Optional::empty);
    controls.enablePathfind();
    setAxis(1, -.4);
    setButton(1, true);
    setButton(2, true);
    notifyDs();
    controls.update();

    assertEquals(Assist.NONE, controls.assist());
    assertFalse(controls.alignmentHeld());
    assertEquals(.4, controls.driveRequest().forward(), 1e-6);

    setAxis(1, 0);
    setButton(3, true);
    notifyDs();
    controls.update();

    assertEquals(Assist.HEADING, controls.assist());

    setButton(3, false);
    notifyDs();
    controls.update();
    setButton(4, true);
    notifyDs();
    controls.update();

    assertEquals(Assist.PATHFIND, controls.assist());

    setButton(0, true);
    notifyDs();
    controls.update();

    assertTrue(controls.xLock());
    assertEquals(Assist.NONE, controls.assist());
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
  void buttonPressAndReleaseRoundTripOnTheSameReader() {
    var inputs = new DriverIOInputsAutoLogged();
    var restored = new DriverIOInputsAutoLogged();

    for (boolean pressed : new boolean[] {true, false}) {
      inputs.pathfind = pressed;
      inputs.lateralAlign = pressed;
      inputs.robotRelative = pressed;
      inputs.resetForward = pressed;
      var table = new LogTable(0);
      inputs.toLog(table);
      restored.fromLog(table);

      assertEquals(pressed, restored.lateralAlign);
      assertEquals(pressed, restored.pathfind);
      assertEquals(pressed, restored.robotRelative);
      assertEquals(pressed, restored.resetForward);
    }
  }

  @Test
  void sameButtonsHaveOnlyOneMeaningForEachLayout() {
    for (int i : new int[] {0, 1, 2, 3, 4, 6, 9, 10, 11}) {
      setButton(i, true);
    }
    notifyDs();
    var normal = new DriverIOInputs();
    new DriverIOGamepad(PORT).updateInputs(normal);
    var game = new DriverIOInputs();
    new DriverIOGamepad(PORT, RobotVariant.SUBZERO).updateInputs(game);
    assertTrue(
        normal.xLock
            && normal.slow
            && normal.holdHeading
            && normal.robotRelative
            && normal.alignPose
            && normal.lateralAlign);
    assertTrue(normal.resetForward && game.resetForward);
    assertTrue(normal.pathfind);
    assertFalse(normal.back || normal.a || normal.b || normal.x || normal.y || normal.rb);
    assertTrue(game.back);
    assertFalse(game.pathfind);
    assertTrue(game.a && game.b && game.x && game.y && game.rb && game.slow);
    assertFalse(
        game.xLock
            || game.holdHeading
            || game.robotRelative
            || game.alignPose
            || game.lateralAlign);
  }

  @Test
  void gameActionsComeFromTheLastSnapshotAndReleaseTogether() {
    var controls =
        new DriverControls(new DriverIOGamepad(PORT, RobotVariant.SUBZERO), Optional::empty);
    DriverStationSim.setJoystickAxesAvailable(PORT, 0b111111);
    setAxis(Axis.LEFT_TRIGGER.value, .49);
    setAxis(Axis.RIGHT_TRIGGER.value, .49);
    notifyDs();
    controls.update();
    assertFalse(controls.requested(Intent.GROUND_PICKUP));
    assertFalse(controls.requested(Intent.PREPARE_SCORE));

    setAxis(Axis.LEFT_TRIGGER.value, 1);
    setAxis(Axis.RIGHT_TRIGGER.value, 1);
    setButton(Button.RIGHT_BUMPER.value, true);
    setButton(Button.FACE_RIGHT.value, true);
    setButton(Button.FACE_LEFT.value, true);
    setButton(Button.BACK.value, true);
    notifyDs();
    assertFalse(controls.requested(Intent.CONFIRM_SCORE));

    controls.update();
    assertTrue(controls.requested(Intent.GROUND_PICKUP));
    assertTrue(controls.requested(Intent.PREPARE_SCORE));
    assertTrue(controls.requested(Intent.CONFIRM_SCORE));
    assertTrue(controls.requested(Intent.RETRACT));
    assertTrue(controls.requested(Intent.TOGGLE_MODE));
    assertTrue(controls.requested(Intent.CHANGE_SIDE));
    assertFalse(controls.driveRequest().slow());
    assertFalse(controls.pathfindHeld());

    clearJoystick();
    setAxis(Axis.LEFT_TRIGGER.value, 0);
    setAxis(Axis.RIGHT_TRIGGER.value, 0);
    notifyDs();
    controls.update();

    for (var intent : Intent.values()) {
      assertFalse(controls.requested(intent), intent.name());
    }
  }
}
