// 四张地图使用同一份编辑点。额外的过门切向来自实际桩位与门序。
// 完整走过建轨流程，检查任务约束不会泄漏到下一次普通寻路。
package frc.robot.opmode.auto;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldConstants;
import frc.robot.field.NavigationFixture;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.input.ChoreoWaypoints;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.planner.PathfindingRig;
import frc.robot.pathplanning.planner.RoutePlanner.PlanningStatus;
import frc.robot.pathplanning.planner.TrajectorySegment;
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

  private final NavigationGrid grid = NavigationFixture.practice();
  private final PathfindingRig rig = new PathfindingRig(grid);
  private final List<Point> edited = ChoreoWaypoints.load(PracticeThreePostOpMode.NAME);
  private final List<Point> points = PracticeThreePostOpMode.withTangents(edited);
  private final MotionChecks checks = new MotionChecks(grid, PracticeThreePostOpMode::clearsPosts);

  @Test
  void onlyThreePostReservesThePracticeBoxAndSoftPosts() {
    assertEquals(90, points.getFirst().tangent().getDegrees(), 1e-9);

    var west = new Translation2d(3, 5);
    var east = new Translation2d(5, 5);

    assertTrue(grid.isSegmentFree(west, east));
    assertTrue(checks.canTraverse(west, west));
    assertTrue(checks.canTraverse(east, east));
    assertFalse(checks.canTraverse(west, east));
    // 0.90 m 方车的外接半径加上 5 cm 余量与 12 cm 桩半径，界限在 0.806 和 0.807 m 之间。
    assertFalse(checks.canTraverse(new Translation2d(3, 5.806), new Translation2d(5, 5.806)));
    assertTrue(checks.canTraverse(new Translation2d(3, 5.807), new Translation2d(5, 5.807)));
    assertThrows(UnsupportedOperationException.class, FieldConstants.POSTS::clear);
    assertFalse(checks.canTraverse(west, new Translation2d(3, 2)));
    assertEquals(16, points.size());
    assertEquals(6, points.getLast().extraTurns());
    assertEquals(2.22, points.get(3).maxSpeed(), 1e-9);
  }

  @Test
  void selectedMapChecksTheSameEditorPoints() {
    for (var year : List.of("2024", "2025", "2026")) {
      var map = NavigationFixture.load(year, year);

      assertTrue(map.ready());
      assertFalse(map.isCellFree(edited.get(3).pose().getTranslation()));
      var origin = new Pose2d(2.25, 4.05, Rotation2d.ZERO);
      var motion = new MotionChecks(map, null);
      assertTrue(map.isCellFree(origin.getTranslation()));
      assertFalse(motion.canStart(origin, new ChassisVelocities(), edited));
    }
  }

  @Test
  void threePostPlansFromMeasuredStartAndKeepsAllGates() {
    var planner = rig.planner;

    var start = new Pose2d(1.2, 4, Rotation2d.ZERO);
    var zero = new ChassisVelocities();
    assertTrue(checks.canStart(start, zero, points));
    planner.startPathSearch(start, points, checks::canTraverse);

    for (int i = 0; i < points.size(); i++) {
      assertEquals(i + 1, rig.submitted);
      rig.offerLeg();
      assertEquals(PlanningStatus.IN_PROGRESS, planner.advancePlanning(start, zero));
    }

    var plan = assertInstanceOf(TrajectorySegment.class, planner.advancePlanning(start, zero));

    assertEquals(start, plan.poses()[0]);
    assertEquals(points.getLast().pose(), plan.poses()[plan.poses().length - 1]);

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
      var radius = position.minus(position.nearest(FieldConstants.POSTS));
      var direction = gate.direction();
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
      angle += current.pose.getRotation().minus(previous.pose.getRotation()).getRadians();
      previous = current;
    }

    assertEquals(12 * Math.PI, angle, 1e-6);

    var a = new Translation2d(1.1, 5);
    var b = new Translation2d(3, 5);

    assertTrue(grid.isSegmentFree(a, b));
    assertFalse(checks.canTraverse(a, b));
  }

  @Test
  void threePostSearchExclusionsDoNotCarryOverToTheNextGoal() {
    var planner = rig.planner;
    var start = new Translation2d(3, 5);
    var post = new Translation2d(2, 5);

    assertTrue(planner.map().isCellFree(post));

    // 从第一根桩的另一侧起步，检查提交给搜索器的排除格。
    var pose = new Pose2d(start, Rotation2d.ZERO);
    planner.startPathSearch(pose, points, checks::canTraverse);

    assertEquals(
        PlanningStatus.IN_PROGRESS, planner.advancePlanning(pose, new ChassisVelocities()));
    assertEquals(1, rig.submitted);
    assertTrue(rig.excludes(post, .2));

    rig.offer(start, post, rig.goal);
    planner.pollInputs();

    assertEquals(
        PlanningStatus.IN_PROGRESS, planner.advancePlanning(pose, new ChassisVelocities()));

    planner.cancel();
    planner.startPathSearch(pose, FieldConstants.GOAL);

    assertEquals(2, rig.submitted);
    assertFalse(rig.excludes(post, .2));
    assertTrue(grid.isSegmentFree(start, post));
  }
}
