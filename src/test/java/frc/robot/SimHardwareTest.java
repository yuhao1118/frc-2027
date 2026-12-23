// 用临时服务清单验证桌面启动只允许一套设备接线。额外实现不会真的连接到设备。
// 构造物理场地中途出错时，同一资源只能释放，不能继续启动。
package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.RobotContainer.SimHardware;
import frc.robot.field.FieldAssembly;
import frc.robot.superstructure.GameContext.Feeding;
import frc.sim.combata.RobotHardwareSim;
import java.io.IOException;
import java.net.URL;
import java.net.URLClassLoader;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Collections;
import java.util.Enumeration;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.LogTable;

public class SimHardwareTest {
  private static final String SERVICES = "META-INF/services/" + SimHardware.class.getName();

  public static final class Other implements SimHardware {
    @Override
    public void connect(Ports ports) {
      fail("遇到重复接线不能创建设备");
    }

    @Override
    public void beforeInputs(Feeding feeding) {
      fail();
    }

    @Override
    public void close() {}
  }

  @Test
  void missingOrConflictingServicesDoNotFallBack(@TempDir Path temp) throws IOException {
    var thread = Thread.currentThread();
    var original = thread.getContextClassLoader();
    try (var empty =
        new URLClassLoader(new URL[0], original) {
          @Override
          public Enumeration<URL> getResources(String name) throws IOException {
            if (name.equals(SERVICES)) return Collections.emptyEnumeration();
            return super.getResources(name);
          }
        }) {
      thread.setContextClassLoader(empty);
      assertThrows(IllegalStateException.class, RobotContainer::loadSimHardware);
      var file = temp.resolve(SERVICES);
      Files.createDirectories(file.getParent());
      Files.writeString(file, Other.class.getName());
      try (var second = new URLClassLoader(new URL[] {temp.toUri().toURL()}, original)) {
        thread.setContextClassLoader(second);
        assertThrows(IllegalStateException.class, RobotContainer::loadSimHardware);
      }
    } finally {
      thread.setContextClassLoader(original);
    }
  }

  @Test
  void startupFailureCanBeClosedTwice() {
    var hardware = RobotContainer.loadSimHardware();
    assertInstanceOf(RobotHardwareSim.class, hardware);
    String previous = System.setProperty("frc.sim.pose", "8,4,0");
    try {
      var map = FieldAssembly.practiceField();
      assertThrows(
          IllegalArgumentException.class,
          () ->
              hardware.connect(
                  new SimHardware.Ports(
                      RobotVariant.STANDARD, null, null, List.of(), 13, map, null)));
      assertThrows(
          IllegalStateException.class,
          () ->
              hardware.connect(
                  new SimHardware.Ports(
                      RobotVariant.STANDARD, null, null, List.of(), 13, map, null)));
      hardware.close();
    } finally {
      hardware.close();
      if (previous == null) System.clearProperty("frc.sim.pose");
      else System.setProperty("frc.sim.pose", previous);
    }
  }

  @Test
  void legacyAndExplicitVehicleIdentityStaySeparate() {
    var log = new LogTable(0);
    var table = log.getSubtable("Robot/Variant");
    var startup = new RobotVariant.Startup();
    startup.fromLog(table);
    assertEquals(RobotVariant.STANDARD, startup.variant);
    log.getSubtable("Arm/Inputs").put("PositionRad", 1.25);
    assertThrows(IllegalArgumentException.class, () -> startup.fromLog(table));
    table.put("Schema", 1);
    assertThrows(IllegalArgumentException.class, () -> startup.fromLog(table));
    table.put("Id", "subzero-2025");
    startup.fromLog(table);
    assertEquals(RobotVariant.SUBZERO, startup.variant);
    table.put("Schema", 2);
    assertThrows(IllegalArgumentException.class, () -> startup.fromLog(table));
  }
}
