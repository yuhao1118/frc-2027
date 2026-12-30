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
    // 车头朝 −X，保险杠半长 456.936 mm，接触前后各留 20 mm。
    clear("2024", "5.532436,0,180");
    solid("2024", "5.492436,0,180");
    clear("2024", "2.5705,0,180");
    solid("2024", "2.5705,-1.2945,180");
    solid("2024", "7.5205,-1.4445,180");
    solid("2024", "7.6705,3.5055,180");
    clear("2024", "7.6705,-3.3445,180");

    clear("2025", "5.593336,0,180");
    solid("2025", "5.553336,0,180");
    clear("2025", "0.004,1.526,180");
    solid("2025", "0.004,0,180");
    solid("2025", "8.174,-3.424,180");
    solid("2025", "-4.286,0,180");

    clear("2026", "4.718736,0.0145,180");
    solid("2026", "4.678736,0.0145,180");
    clear("2026", "3.6445,3.3945,180");
    solid("2026", "3.6445,3.1845,180");
    clear("2026", "3.6445,1.5345,180");
    solid("2026", "7.2105,0.7245,180");
    solid("2026", "-3.6295,-2.5655,180");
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
