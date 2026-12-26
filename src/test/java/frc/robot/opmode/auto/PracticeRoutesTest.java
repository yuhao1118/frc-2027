// 验证完整练习图的三桩软障碍和固定训练路线。
// 所有运行模式共用一张预热表，四个 Utility 只能走已核准的标准文件。
package frc.robot.opmode.auto;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Constants.Mode;
import frc.robot.field.NavigationFixture;
import frc.robot.pathplanning.pathloader.ChoreoPathLoader;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

class PracticeRoutesTest {
  @Test
  void onlyThreePostReservesThePracticeBoxAndSoftPosts() {
    var grid = NavigationFixture.practice();
    var gates = new ChoreoPathLoader().loadWaypoints(PracticeRoutes.THREE_POST, Mode.SIM);
    var route = PracticeRoutes.threePost(grid, gates);
    assertEquals(16, route.tangents().size());
    assertEquals(90, route.tangents().getFirst().getDegrees(), 1e-9);
    var west = new Translation2d(3, 5);
    var east = new Translation2d(5, 5);
    assertTrue(grid.isSegmentFree(west, east));
    assertTrue(route.allowsSegment().test(west, west));
    assertTrue(route.allowsSegment().test(east, east));
    assertFalse(route.allowsSegment().test(west, east));
    assertFalse(route.allowsSegment().test(west, new Translation2d(3, 2)));
    assertTrue(
        route.excludedCells().stream().anyMatch(p -> p.getDistance(new Translation2d(4, 5)) < .2));
    assertTrue(PracticeRoutes.threePost(grid, gates.subList(1, gates.size())).points().isEmpty());
  }

  @Test
  void trainingAndDesktopOnlyPreloadTheFourApprovedFixedCourses() {
    try (var layout = NavigationFixture.practiceLayout()) {
      var choices = AutoFactory.loadRoutes(layout, new ChoreoPathLoader());
      assertEquals(
          Set.of("course-double-eight", "course-slalom", "course-sprint", "practice-obstacle"),
          choices.keySet());
      for (var entry : choices.entrySet()) {
        var route = entry.getValue();
        var course = entry.getKey().substring(entry.getKey().indexOf('-') + 1);
        assertTrue(route.blueOnly());
        assertEquals("practice-v3-6766-a-standard-" + course, route.path().orElseThrow().name());
        assertEquals(3, route.limits().maxSpeedMetersPerSecond());
        assertEquals(3, route.limits().maxAccelMetersPerSecondSquared());
      }
    }
  }
}
