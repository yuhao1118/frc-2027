// 用原生搜索对照同一组目标在畅通和受阻时生成的路径。
// 检查出边属于哪个点、每段实际约束、重复到访编号和不能替代的终点。
package frc.robot.pathplanning;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.commandsv3.AutoBindings;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.ConditionTransition;
import com.pathplanner.lib.path.PathPlannerPath.DistanceTransition;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.pathfinding.GridPathfinder;
import frc.robot.field.NavigationFixture;
import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;

class WaypointPathTest {
  private static final PathConstraints MODEL = new PathConstraints(4, 10, 12);
  private static final PathConstraints LIMITED = new PathConstraints(1.25, 10, 12);
  private static final EndTolerance STOP = new EndTolerance(.01, Math.toRadians(1.5));
  private static final Pose2d A = new Pose2d(2, 0, Rotation2d.fromDegrees(32));
  private static final Pose2d B = new Pose2d(4, 0, Rotation2d.PI);

  @BeforeAll
  static void setup() {
    assertTrue(HAL.initialize());
  }

  private static PathPlannerPath search(GridPathfinder finder, Pose2d from, Pose2d to) {
    finder.setStartPosition(from.getTranslation());
    finder.setGoalPosition(to.getTranslation());
    return finder.getPathUpdate(from.getTranslation(), null, null, MODEL, to.getRotation(), STOP);
  }

  @Test
  void onlyCornersGetDistanceHandoffsAndFullSpeed(@TempDir Path directory) throws IOException {
    var finder = NavigationFixture.open(directory).pathfinder();
    var goals = List.of(A, B, A);
    var bindings = new AutoBindings();
    var route = new WaypointPath(goals, bindings, point -> point.equals(A));
    var from = Pose2d.ZERO;
    for (int i = 0; i < goals.size(); i++) {
      var to = goals.get(i);
      assertTrue(route.setSegment(i, from.getTranslation(), search(finder, from, to)));
      from = to;
    }
    var straight = route.build(MODEL, .10);
    assertEquals(3, straight.nodes().size());
    assertEquals("visit-1", straight.root().id());
    assertTrue(bindings.condition("visit-1"));
    assertFalse(bindings.condition("visit-2"));
    assertEquals("visit-3", straight.nodes().getLast().id());
    assertEquals(
        new ConditionTransition("visit-1"), straight.outgoing("visit-1").getFirst().transition());

    var wall = new Pair<>(new Translation2d(2.7, -.4), new Translation2d(3.3, .4));
    finder.setDynamicObstacles(List.of(wall), A.getTranslation());
    var bypass = search(finder, A, B);
    assertTrue(bypass.nodes().size() > 2);
    assertTrue(route.setSegment(1, A.getTranslation(), bypass));
    assertTrue(route.setSegment(2, B.getTranslation(), search(finder, B, A)));
    var path = route.build(LIMITED, .20);
    bindings.validateConditions(path.conditionNames());
    assertEquals(straight.conditionNames(), path.conditionNames());
    for (var node : path.nodes()) {
      var outgoing = path.outgoing(node.id());
      if (node.id().startsWith("corner-")) {
        assertEquals(new DistanceTransition(.20), outgoing.getFirst().transition());
        assertEquals(MODEL, node.waypoint().constraints());
      } else {
        assertEquals(LIMITED, node.waypoint().constraints());
        if (!outgoing.isEmpty()) {
          assertEquals(new ConditionTransition(node.id()), outgoing.getFirst().transition());
        }
      }
    }
    assertEquals(STOP, path.nodes().getLast().endTolerance());

    var defaults = route.build(MODEL, 0);
    var firstCorner = defaults.outgoing("visit-1").getFirst().targetId();
    assertSame(bypass.nodes().get(1).waypoint(), defaults.node(firstCorner).waypoint());
    assertSame(bypass.nodes().getLast().waypoint(), defaults.node("visit-2").waypoint());
    assertEquals(
        bypass.outgoing(bypass.root().id()).getFirst().transition(),
        defaults.outgoing(firstCorner).getFirst().transition());
  }

  @Test
  void onlyAnExactSegmentCanConnectRequiredPoints(@TempDir Path directory) throws IOException {
    var finder = NavigationFixture.open(directory).pathfinder();
    var bindings = new AutoBindings();
    var route = new WaypointPath(List.of(A), bindings, p -> false);
    assertFalse(route.setSegment(0, Translation2d.ZERO, null));
    assertFalse(route.setSegment(0, Translation2d.ZERO, search(finder, B, A)));
    var occupied = new Pair<>(new Translation2d(1.95, -.05), new Translation2d(2.05, .05));
    finder.setDynamicObstacles(List.of(occupied), Translation2d.ZERO);
    var neighbor = search(finder, Pose2d.ZERO, A);
    assertNotNull(neighbor);
    assertFalse(route.setSegment(0, Translation2d.ZERO, neighbor));
    finder.setDynamicObstacles(List.of(), A.getTranslation());
    var turn = search(finder, A, A);
    assertTrue(route.setSegment(0, A.getTranslation(), turn));
    var path = route.build(MODEL, .10);
    assertEquals(1, path.nodes().size());
    assertEquals(A.getRotation(), path.root().waypoint().rotation());
    assertTrue(path.conditionNames().isEmpty());
  }
}
