// 用临时服务清单验证桌面启动只允许一套设备接线。额外实现不会真的连接到设备。
// 构造物理场地中途出错时，同一资源只能释放，不能继续启动。
package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import combata.CombatASimulation;
import frc.robot.RobotContainer.SimHardware;
import frc.robot.field.FieldDefinition;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.vision.VisionAssembly;
import frc.robot.subsystems.vision.VisionConfig;
import java.io.IOException;
import java.net.URL;
import java.net.URLClassLoader;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Collections;
import java.util.Enumeration;
import java.util.List;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.fields.Field;

public class SimHardwareTest {
  private static final String SERVICES = "META-INF/services/" + SimHardware.class.getName();

  public static final class Other implements SimHardware {
    @Override
    public VisionConfig configureCameras(VisionConfig config) {
      return fail("遇到重复接线不能创建设备");
    }

    @Override
    public void connect(
        DriveIOSim.Ports drive,
        ElevatorIOSim.Ports elevator,
        List<VisionAssembly.Port> cameras,
        int pdp,
        Field field) {
      fail("遇到重复接线不能创建设备");
    }

    @Override
    public void beforeInputs() {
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
            if (name.equals(SERVICES)) {
              return Collections.emptyEnumeration();
            }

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

  @Tag("world")
  @Test
  void startupFailureCanBeClosedTwice() {
    String previous = System.setProperty("frc.sim.pose", "8,4,0");

    try (var hardware = RobotContainer.loadSimHardware()) {
      assertInstanceOf(CombatASimulation.class, hardware);
      var map = FieldDefinition.forWorld("practice").loadField();

      assertThrows(
          IllegalArgumentException.class, () -> hardware.connect(null, null, List.of(), 13, map));
      assertThrows(
          IllegalStateException.class, () -> hardware.connect(null, null, List.of(), 13, map));

      hardware.close();
    } finally {
      if (previous == null) {
        System.clearProperty("frc.sim.pose");
      } else {
        System.setProperty("frc.sim.pose", previous);
      }
    }
  }
}
