// 四张地图使用同一份编辑点。额外的过门切向来自实际桩位与门序。
// 完整走过建轨流程，检查任务约束不会泄漏到下一次普通寻路。
package frc.robot.opmode.auto;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldGrid;
import frc.robot.field.NavigationFixture;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.planner.PathfindingRig;
import frc.robot.pathplanning.planner.RoutePlanner.Ready;
import frc.robot.pathplanning.planner.RoutePlanner.Signal;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class PracticeThreePostOpModeTest {
  @BeforeAll
  static void hal() {
    HAL.initialize();
  }

  private final FieldGrid grid = NavigationFixture.practice();
  private final PathfindingRig rig = new PathfindingRig(grid);
  private final RouteGoal route = PracticeThreePostOpMode.loadGoal(grid);

  @Test
  void onlyThreePostReservesThePracticeBoxAndSoftPosts() {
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
    assertEquals(16, route.points().size());
    assertEquals(6, route.points().getLast().extraTurns());
    assertEquals(2.22, route.points().get(3).maxSpeed(), 1e-9);
  }

  @Test
  void selectedMapChecksTheSameEditorPoints() {
    for (var year : List.of("2024", "2025", "2026")) {
      var map = NavigationFixture.load(year, year);
      var goal = PracticeThreePostOpMode.loadGoal(map);

      assertEquals(route.points(), goal.points());
      assertTrue(map.ready());
      assertFalse(map.isCellFree(goal.points().get(3).pose().getTranslation()));
      assertFalse(goal.validFor(map));
    }
  }

  @Test
  void threePostPlansFromMeasuredStartAndKeepsAllGates() {
    var planner = rig.planner;
    var points = route.points();

    assertTrue(route.validFor(grid));

    var start = new Pose2d(1.2, 4, Rotation2d.ZERO);
    planner.start(route, 0, start);
    var zero = new ChassisVelocities();

    for (int i = 0; i < points.size(); i++) {
      assertEquals(Signal.WAITING, planner.poll(start, zero));
    }

    var plan = assertInstanceOf(Ready.class, planner.poll(start, zero)).segment();

    assertEquals(start, plan.poses()[0]);
    assertEquals(route.target(), plan.poses()[plan.poses().length - 1]);

    int matched = 0;

    for (var sample : plan.poses()) {
      if (matched < points.size()
          && sample.getTranslation().getDistance(points.get(matched).pose().getTranslation())
              < .001) {
        matched++;
      }
    }

    assertEquals(16, matched);

    // 切向描述行进方向，车头同时在自转。
    for (var gate : plan.gates()) {
      var position = gate.pose().getTranslation();
      var radius = position.minus(position.nearest(grid.definition().posts()));
      var direction = gate.direction().orElseThrow();
      assertEquals(0, radius.dot(new Translation2d(1, direction)), .02);
    }

    var first = plan.gates().getFirst();

    assertTrue(first.crossingForward(new ChassisVelocities(0, 1, 0)));
    assertFalse(first.crossingForward(new ChassisVelocities(0, -1, 0)));
    assertFalse(first.crossingForward(new ChassisVelocities(1, .09, 0)));
    assertTrue(plan.multiTurn());
    assertTrue(plan.duration() < 14);

    double angle = 0;
    var previous = plan.sample(0);

    for (int i = 1; i <= 1000; i++) {
      var current = plan.sample(plan.duration() * i / 1000.);
      angle += current.pose().getRotation().minus(previous.pose().getRotation()).getRadians();
      previous = current;
    }

    assertEquals(12 * Math.PI, angle, 1e-6);

    var a = new Translation2d(1.1, 5);
    var b = new Translation2d(3, 5);

    assertTrue(grid.isSegmentFree(a, b));
    assertFalse(route.canTraverse(grid, a, b));
  }

  @Test
  void threePostSearchExclusionsDoNotCarryOverToTheNextGoal() {
    var planner = rig.planner;
    var start = new Translation2d(3, 5);
    var post = new Translation2d(2, 5);

    assertTrue(planner.map().isCellFree(post));

    // 从第一根桩的另一侧起步，让首段无法直连，检查真正提交给搜索器的排除格。
    var pose = new Pose2d(start, Rotation2d.ZERO);
    planner.start(route, 0, pose);

    assertEquals(Signal.WAITING, planner.poll(pose, new ChassisVelocities()));
    assertEquals(1, rig.submitted);
    assertTrue(rig.excludes(post, .2));

    rig.offer(start, post, rig.goal);
    planner.readInputs();

    assertEquals(Signal.WAITING, planner.poll(pose, new ChassisVelocities()));

    planner.start(RouteGoal.toPose("map", grid.goal()), 0, pose);

    assertEquals(2, rig.submitted);
    assertFalse(rig.excludes(post, .2));
    assertTrue(grid.isSegmentFree(start, post));
  }
}
