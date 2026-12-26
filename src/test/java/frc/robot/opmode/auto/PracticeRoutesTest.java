// 核对本车菜单、文件与控制档位。地图只影响可用入口，不能替驾驶站挑选科目。
// 旧回放同一个菜单名可对应两条轨迹。遇到不完整或不可能的组合必须报错。
package frc.robot.opmode.auto;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Constants.Mode;
import frc.robot.field.FieldAssembly;
import frc.robot.field.NavigationFixture;
import frc.robot.pathplanning.pathloader.ChoreoPathLoader;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;

class PracticeRoutesTest {
  @Test
  void normalMenuExcludesOnlyTheKnownLegacyEntriesAndIncompatibleThreePost() {
    var names = AutoFactory.hiddenAutos(FieldAssembly.PRACTICE, false);
    assertEquals(11, names.size());
    assertEquals(
        Set.of(
            "Hold",
            "straight",
            "arc",
            "example",
            "course-double-eight",
            "course-slalom",
            "course-sprint",
            "practice-obstacle",
            "open-sprint",
            "open-slalom",
            "open-double-eight"),
        Set.copyOf(names));
    var season = AutoFactory.hiddenAutos("sim-2025", false);
    assertEquals(12, season.size());
    assertTrue(season.containsAll(names));
    assertTrue(season.contains("practice-three-post"));
    assertEquals(season, AutoFactory.hiddenAutos(FieldAssembly.PRACTICE, true));
  }

  @Test
  void trainingAndDesktopOnlyPreloadTheFourApprovedFixedCourses() {
    try (var layout = NavigationFixture.practiceLayout()) {
      for (var mode : List.of(Mode.SIM, Mode.COMBAT_A, Mode.COMBAT_B)) {
        var choices = AutoFactory.loadRoutes(layout, mode, new ChoreoPathLoader());
        assertEquals(
            Set.of("course-double-eight", "course-slalom", "course-sprint", "practice-obstacle"),
            choices.keySet());
        for (var entry : choices.values()) {
          assertTrue(entry.blueOnly());
          assertTrue(entry.path().orElseThrow().name().contains("-standard-"));
        }
      }
    }
  }

  @Test
  void replayStillPreloadsBothPacesAndExamples() {
    try (var layout = NavigationFixture.practiceLayout()) {
      var choices = AutoFactory.loadRoutes(layout, Mode.REPLAY, new ChoreoPathLoader());
      assertEquals(10, choices.size());
      for (var name : List.of("double-eight", "slalom", "sprint")) {
        var standard = choices.get("course-" + name);
        var open = choices.get("open-" + name);
        assertEquals("practice-v3-6766-a-standard-" + name, standard.path().orElseThrow().name());
        assertEquals("practice-v3-6766-a-open-" + name, open.path().orElseThrow().name());
        assertEquals(3, standard.limits().maxSpeedMetersPerSecond());
        assertEquals(
            DriveConfig.combatA().drive().maxVelocity(), open.limits().maxSpeedMetersPerSecond());
        assertEquals(5, open.limits().maxAccelMetersPerSecondSquared());
      }
    }
  }

  @Test
  void legacyFileChoiceCannotLeakIntoNewLogs() {
    var table = new LogTable(0);
    var inputs = new PracticeRoutes.Legacy();
    assertThrows(IllegalArgumentException.class, () -> inputs.fromLog(table));
    table.put("Vehicle", "6766-a");
    table.put("RouteSet", "double-eight");
    inputs.fromLog(table);
    assertThrows(IllegalArgumentException.class, inputs::routes);
    for (var pace : List.of("standard", "open")) {
      table.put("Pace", pace);
      inputs.fromLog(table);
      assertEquals(1, inputs.routes().size());
      var selected = inputs.routes().getFirst();
      assertEquals("course-double-eight", selected.menu());
      assertEquals("practice-v3-6766-a-" + pace + "-double-eight", selected.file());
    }
    table.put("RouteSet", "free");
    inputs.fromLog(table);
    assertThrows(IllegalArgumentException.class, inputs::routes);
    table.put("Pace", "standard");
    inputs.fromLog(table);
    assertTrue(inputs.includesExamples());
    assertEquals(4, inputs.routes().size());
    table.put("RouteSet", "all");
    inputs.fromLog(table);
    assertFalse(inputs.includesExamples());
    assertEquals(4, inputs.routes().size());
    table.put("RouteSet", "bogus");
    inputs.fromLog(table);
    assertThrows(IllegalArgumentException.class, inputs::routes);
  }
}
