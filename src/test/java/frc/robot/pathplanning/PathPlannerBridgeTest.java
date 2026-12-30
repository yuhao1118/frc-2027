// 原生跟随器与轮组生成器使用同一份车辆约束。
// 收紧平移速度不改变车模和转向约束。跟随器直接使用传入的原生路径。
package frc.robot.pathplanning;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.ConditionTransition;
import com.pathplanner.lib.path.PathPlannerPath.DistanceTransition;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.path.Waypoint;
import frc.robot.field.FieldDefinition;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.FakeDriveIO;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class PathPlannerBridgeTest {
  @Test
  void waypointConstraintsDoNotSlowCornersOrSkipRevisits() {
    var model = new PathConstraints(4, 10, 12);
    var requested = new PathConstraints(1.3, 3, 5);
    var handoff = new DistanceTransition(.20);
    var start = Waypoint.pose(Translation2d.ZERO, Rotation2d.ZERO, model);
    var corner = Waypoint.pose(new Translation2d(1, 1), Rotation2d.ZERO, model);
    var end = Waypoint.pose(new Translation2d(2, 0), Rotation2d.ZERO, model);
    var outbound = PathPlannerPath.fromWaypoints(List.of(start, corner, end));
    var inbound = PathPlannerPath.fromWaypoints(List.of(end, corner, start));
    var path = PathPlannerBridge.appendSegment(null, outbound.nodes(), 1, requested, handoff);
    PathPlannerBridge.appendSegment(path, inbound.nodes(), 2, requested, handoff);
    var route = path.build();

    assertEquals(4, route.nodes().size());
    assertEquals(model, route.root().waypoint().constraints());
    assertEquals(requested, route.node("visit-1").waypoint().constraints());
    assertEquals(handoff, route.outgoing(route.root().id()).getFirst().transition());
    var condition = new ConditionTransition(PathPlannerBridge.AT_WAYPOINT);
    assertEquals(condition, route.outgoing("visit-1").getFirst().transition());
    assertEquals(start.position(), route.node("visit-2").waypoint().position());
  }

  @Test
  void eachRobotOwnsItsModelAndLimits() {
    assertTrue(HAL.initialize());
    TunableRegistry.registerBackend("/Pathfinding", new MockTunableBackend());
    for (var config : List.of(DriveConfig.combatA(), DriveConfig.combatB())) {
      var state = new PoseState(() -> 0);
      try (var drive = new Drive(new FakeDriveIO(), config, () -> false, () -> 0, state);
          var paths =
              new PathPlannerBridge(
                  drive,
                  state,
                  FieldDefinition.PRACTICE.loadField(),
                  FieldNavigationGrid.unavailable("test"))) {
        assertSame(drive, paths.drive());
        assertSame(state, paths.poseState());
        assertTrue(paths.followerGains().isPresent());
        var limits = paths.pathConstraints();
        assertEquals(
            Math.min(
                config.drive().maxVelocity(), drive.robotConfig().moduleConfig.maxDriveVelocityMPS),
            limits.maxVelocityMPS());
        assertEquals(limits, paths.pathConstraints(100));
        for (double invalid : new double[] {0, -1, Double.NaN, Double.POSITIVE_INFINITY}) {
          assertThrows(IllegalArgumentException.class, () -> paths.pathConstraints(invalid));
        }
        var slower = paths.pathConstraints(.5);
        assertEquals(.5, slower.maxVelocityMPS());
        assertEquals(limits.maxAngularVelocityRadPerSec(), slower.maxAngularVelocityRadPerSec());
        assertEquals(
            limits.maxAngularAccelerationRadPerSecSq(), slower.maxAngularAccelerationRadPerSecSq());

        var route =
            PathPlannerPath.fromWaypoints(
                List.of(
                    Waypoint.pose(Translation2d.ZERO, Rotation2d.ZERO, limits),
                    Waypoint.pose(new Translation2d(1, 0), Rotation2d.ZERO, limits),
                    Waypoint.pose(new Translation2d(1, 1), Rotation2d.ZERO, limits)),
                new EndTolerance(.012, .017));
        var follower = paths.newFollower(route, paths.followerGains().orElseThrow());
        assertSame(route, follower.path());
        assertEquals(
            new DistanceTransition(.25), route.outgoing(route.root().id()).getFirst().transition());
      }
    }
  }
}
