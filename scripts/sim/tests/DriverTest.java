// 直接从 WPILib 驾驶站读取手柄状态，验证按住、松开、断连和不同端口。
// 这些测试只初始化桌面 HAL，不启用生产 Robot 或真实设备。
package acceptance;

import static org.junit.jupiter.api.Assertions.*;

import java.util.Arrays;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.DriverStationJNI;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import sim.SimDriver.Mode;
import sim.SimDriver.Pad;
import sim.SimDriver.Station;
import sim.SimDriver2027;

class DriverTest {
  private SimDriver2027 driver;

  @BeforeEach
  void prepare() {
    assertTrue(HAL.initialize());
    DriverStationSim.resetData();
    DriverStationBackend.addOpMode(RobotMode.TELEOPERATED, "Drive");
    DriverStationBackend.addOpMode(RobotMode.UTILITY, "Calibrate");
    DriverStationBackend.publishOpModes();
    driver = new SimDriver2027();
  }

  @AfterEach
  void reset() {
    driver.detach();
    DriverStationBackend.clearOpModes();
    DriverStationSim.resetData();
  }

  @Test
  void readsTwoPortsAndDisconnects() {
    driver.select(Station.BLUE, Mode.TELEOP, "Drive");
    driver.pad(0, Pad.CENTER);
    driver.pad(1, Pad.CENTER);
    driver.send(false);
    var p = new Gamepad(0);
    // 与 DriverIOGamepad 相同，读未经默认死区变换的轴值。
    p.setLeftYDeadband(0);
    p.setRightXDeadband(0);
    var second = new Gamepad(1);
    assertTrue(p.isConnected());
    assertEquals(AllianceStationID.BLUE_1, DriverStationSim.getAllianceStationId());
    driver.pad(0, new Pad(true, 0.25, -0.5, 0.75, true, true, false));
    driver.send(true);
    assertTrue(p.getDpadUpButton() && p.getFaceRightButton());
    assertFalse(second.getFaceRightButton());
    assertEquals(-0.5, p.getLeftY(), 1e-6);
    assertEquals(0.75, p.getRightX(), 1e-6);
    driver.send(true);
    assertTrue(p.getDpadUpButton());
    driver.pad(0, new Pad(true, 0, 0, 0, false, false, true));
    driver.send(true);
    assertTrue(p.getDpadDownButton());
    assertFalse(p.getDpadUpButton());
    driver.pad(0, Pad.CENTER);
    driver.send(false);
    assertFalse(p.getDpadDownButton());
    assertEquals(0, p.getLeftY());
    driver.pad(0, Pad.UNPLUGGED);
    driver.send(false);
    assertFalse(p.isConnected());
    assertTrue(second.isConnected());
    driver.detach();
    assertFalse(DriverStationSim.getDsAttached());
  }

  @Test
  void allianceIsNotDefaulted() {
    driver.select(Station.RED, Mode.TELEOP, "Drive");
    driver.send(false);
    assertEquals(AllianceStationID.RED_1, DriverStationSim.getAllianceStationId());
    driver.select(Station.UNKNOWN, Mode.TELEOP, "Drive");
    driver.send(false);
    assertEquals(AllianceStationID.UNKNOWN, DriverStationSim.getAllianceStationId());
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
    assertThrows(IllegalArgumentException.class, () -> driver.pad(6, Pad.CENTER));
    assertThrows(
        IllegalArgumentException.class, () -> new Pad(true, Double.NaN, 0, 0, false, false, false));
    assertThrows(
        IllegalArgumentException.class, () -> new Pad(true, 0, 0, 1.2, false, false, false));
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
