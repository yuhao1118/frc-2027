// 三桩只提供一组普通编辑点。用四张实际地图核对起步和门序。
// 从实测起点建轨，核对每个点的位姿和累计转角。
package frc.robot.opmode.auto;

import static org.junit.jupiter.api.Assertions.*;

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
import org.wpilib.math.kinematics.ChassisVelocities;

class PracticeThreePostOpModeTest {
  @BeforeAll
  static void hal() {
    HAL.initialize();
  }

  private final NavigationGrid grid = NavigationFixture.practice();
  private final PathfindingRig rig = new PathfindingRig(grid);
  private final List<Point> points = ChoreoWaypoints.load(PracticeThreePostOpMode.NAME);

  @Test
  void selectedMapChecksTheSameEditorPoints() {
    for (var year : List.of("2024", "2025", "2026")) {
      var map = NavigationFixture.load(year, year);

      assertTrue(map.ready());
      assertFalse(map.isCellFree(points.get(3).pose().getTranslation()));
      var origin = new Pose2d(2.25, 4.05, Rotation2d.ZERO);
      var motion = new MotionChecks(map);
      assertTrue(map.isCellFree(origin.getTranslation()));
      assertFalse(motion.canStart(origin, new ChassisVelocities(), points));
    }
  }

  @Test
  void threePostPlansFromMeasuredStartAndKeepsAllGates() {
    var planner = rig.planner;

    var start = new Pose2d(1.2, 4, Rotation2d.ZERO);
    var zero = new ChassisVelocities();
    assertTrue(new MotionChecks(grid).canStart(start, zero, points));
    planner.startPathSearch(start, points);

    for (int i = 0; i < points.size(); i++) {
      assertEquals(i + 1, rig.submitted);
      rig.offerLeg();
      assertEquals(PlanningStatus.IN_PROGRESS, planner.advancePlanning(start, zero));
    }

    var plan = assertInstanceOf(TrajectorySegment.class, planner.advancePlanning(start, zero));

    assertEquals(start, plan.poses()[0]);
    assertEquals(16, plan.gates().size());

    assertEquals(1.1, points.getFirst().maxSpeed());
    assertEquals(1.4, points.getLast().maxSpeed());
    var poses = List.of(plan.poses());
    int next = 0;
    for (var gate : plan.gates()) {
      var point = points.get(gate.number() - 1);
      assertTrue(point.face());

      int offset = poses.subList(next, poses.size()).indexOf(point.pose());
      assertTrue(offset >= 0, point::toString);
      next += offset + 1;
      assertEquals(point.pose().getRotation(), plan.sample(gate.timeSeconds()).pose.getRotation());
    }

    double angle = 0;
    var previous = plan.sample(0);

    for (int i = 1; i <= 1000; i++) {
      var current = plan.sample(plan.duration() * i / 1000.);
      angle += current.pose.getRotation().minus(previous.pose.getRotation()).getRadians();
      previous = current;
    }

    assertEquals(12 * Math.PI, angle, 1e-6);
  }
}
