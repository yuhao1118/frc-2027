// 用图纸上的固定地标复核各年可行通道与接触面。
// 这里仅检查地图和入口，不依赖驾驶表现。
package combata.world;

import static org.junit.jupiter.api.Assertions.*;

import combata.world.WorldOptions.Exercise;
import frc.robot.field.FieldDefinition;
import java.util.List;
import java.util.Properties;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

class SeasonGeometryTest {
  @Tag("world")
  @Test
  void eachSeasonHasAnOpenLaneAndAClosedFace() {
    // 车头朝 +X，0.90 m 方车，接触前后各留 20 mm。
    clear("2024", "2.745,4.1055,0");
    solid("2024", "2.785,4.1055,0");
    clear("2024", "5.7,4.1055,0");
    solid("2024", "5.7,5.4,0");
    solid("2024", "0.75,5.55,0");
    solid("2024", "0.60,0.60,0");
    clear("2024", "0.60,7.45,0");

    clear("2025", "3.1876,4.026,0");
    solid("2025", "3.2276,4.026,0");
    clear("2025", "8.77,2.50,0");
    solid("2025", "8.77,4.026,0");
    solid("2025", "0.60,7.45,0");
    solid("2025", "13.06,4.026,0");

    clear("2026", "3.5587,4.02,0");
    solid("2026", "3.5987,4.02,0");
    clear("2026", "4.626,0.64,0");
    solid("2026", "4.626,0.85,0");
    clear("2026", "4.626,2.50,0");
    solid("2026", "1.06,3.31,0");
    solid("2026", "11.9,6.6,0");
  }

  @Tag("world")
  @Test
  void annualWorldsSupportManualAndPassage() {
    for (String year : List.of("2024", "2025", "2026")) {
      var p = new Properties();

      var options = WorldOptions.parse(Exercise.MANUAL, p, FieldDefinition.forWorld(year));

      WorldOptionsTest.place(options);

      assertTrue(options.definition().layoutId().contains(year));
      assertDoesNotThrow(
          () ->
              WorldOptionsTest.place(
                  WorldOptions.parse(Exercise.PASSAGE, p, FieldDefinition.forWorld(year))));
      assertThrows(
          IllegalArgumentException.class,
          () -> WorldOptions.parse(Exercise.TOUR, p, FieldDefinition.forWorld(year)));
    }

    assertThrows(
        IllegalArgumentException.class,
        () ->
            WorldOptions.parse(
                Exercise.PASSAGE, new Properties(), FieldDefinition.forWorld("practice")));
    assertThrows(IllegalArgumentException.class, () -> place("2023", "2,2,0"));
  }

  private static void clear(String year, String pose) {
    assertDoesNotThrow(() -> place(year, pose), year + " " + pose);
  }

  private static void solid(String year, String pose) {
    assertThrows(IllegalArgumentException.class, () -> place(year, pose), year + " " + pose);
  }

  private static void place(String year, String pose) {
    var p = new Properties();

    p.setProperty("frc.sim.pose", pose);
    WorldOptionsTest.place(WorldOptions.parse(Exercise.MANUAL, p, FieldDefinition.forWorld(year)));
  }
}
