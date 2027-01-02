// 用真实 Commands v3 调度单点寻路和连续跟随，运动只替换传感器与轮组 IO。
// 保留工位停车、途中取消和失准的边界，点间不调用搜索器。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.Centimeters;
import static org.wpilib.units.Units.Degrees;

import frc.robot.field.NavigationFixture;
import frc.robot.lib.vision.ObjectObservation;
import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;

class FollowPathTest extends DriveUtilityFixture {
  private final Sensors sensors = new Sensors();
  private final AtomicBoolean permitted = new AtomicBoolean(true);
  private FollowPath follow;

  @BeforeEach
  void setup(@TempDir Path directory) throws IOException {
    startUtility(sensors);
    drive.resetPose(Pose2d.ZERO);
    useGrid(NavigationFixture.open(directory));
    follow =
        new FollowPath(bridge)
            .withWaypoints(List.of(point(2), point(3)))
            .withPathConstraints(bridge.constraintsForSpeed(1.30))
            .withHandoffDistance(.20)
            .onlyWhile(permitted::get);
  }

  private static Pose2d point(double x) {
    return new Pose2d(x, 0, Rotation2d.ZERO);
  }

  private void sample(double x, double seconds) {
    time = seconds;
    drive.resetPose(point(x));
    tick();
  }

  @Test
  void previewLocksSpeedAndHandoffEvenAfterClearing() {
    follow.recordPreview();
    follow.clearPreview();
    assertThrows(IllegalStateException.class, () -> follow.withWaypoints(List.of(point(1))));
    assertThrows(
        IllegalStateException.class,
        () -> follow.withPathConstraints(bridge.constraintsForSpeed(.5)));
    assertThrows(IllegalStateException.class, () -> follow.withHandoffDistance(.1));
    assertThrows(IllegalStateException.class, () -> follow.withStopTimeout(.5));
  }

  @Test
  void alternateNavigationAndContinuousMotionInOneCoroutine() {
    var enter = new PathfindToPose(bridge).withGoalPose(point(1));
    var next = new PathfindToPose(bridge).withGoalPose(point(4));
    var task =
        Command.requiring(drive)
            .executing(
                cycle -> {
                  if (!cycle.await(enter).successful() || !enter.succeeded()) {
                    return;
                  }
                  if (!cycle.await(follow).successful() || !follow.succeeded()) {
                    return;
                  }
                  cycle.await(next);
                })
            .named("Two stations");
    scheduler.schedule(task);
    tick();
    sample(1, .5);
    assertFalse(scheduler.isRunning(follow));
    sample(1, .61);
    assertTrue(enter.succeeded());
    assertTrue(scheduler.isRunning(follow));
    sensors.odometry.measuredVelocity.vx = .6;
    sample(2, 1.5);
    assertTrue(sensors.odometry.requestedVelocity.vx > 0);
    assertTrue(scheduler.isRunning(follow));
    sensors.odometry.measuredVelocity.vx = 0;
    sample(3, 2.5);
    assertFalse(scheduler.isRunning(next));
    sample(3, 2.61);
    assertTrue(follow.succeeded());
    assertTrue(scheduler.isRunning(next));
    sample(4, 3.5);
    sample(4, 3.61);
    assertTrue(next.succeeded());
    assertFalse(scheduler.isScheduledOrRunning(task));
    assertTrue(sensors.odometry.stopped);
  }

  @Test
  void nativeApproachOnlyConfirmsParkingAtTheLastWaypoint() {
    var joined = new PathfindThenFollowPath(bridge).withWaypoints(List.of(point(1), point(2)));
    scheduler.schedule(joined);
    tick();
    sample(1, 1);
    sample(1, 1.2);
    assertTrue(scheduler.isRunning(joined));
    assertFalse(joined.succeeded());
    sample(2, 2);
    sample(2, 2.11);
    assertTrue(joined.succeeded());
    assertTrue(sensors.odometry.stopped);
  }

  @Test
  void unreachableEntranceCannotSucceedEvenWhenAlreadyAtTheEnd() {
    var wall = new Pair<>(new Translation2d(.4, -4), new Translation2d(.6, 4));
    bridge.grid().pathfinder().setDynamicObstacles(List.of(wall), Translation2d.ZERO);
    var joined = new PathfindThenFollowPath(bridge).withWaypoints(List.of(point(1), point(0)));
    scheduler.schedule(joined);
    tick();
    sample(0, .11);
    assertFalse(scheduler.isScheduledOrRunning(joined));
    assertFalse(joined.succeeded());
    assertTrue(sensors.odometry.stopped);
    assertEquals(0, sensors.odometry.movingWrites);
  }

  @Test
  void passageDoesNotConsumePendingGridUpdates() {
    var finder = bridge.grid().pathfinder();
    finder.setStartPosition(Translation2d.ZERO);
    finder.setGoalPosition(point(4).getTranslation());
    scheduler.schedule(follow);
    tick();
    sample(2, 1);
    assertTrue(finder.isNewPathAvailable());
    assertFalse(follow.succeeded());
    assertTrue(sensors.odometry.requestedVelocity.vx > 0);
    int writes = sensors.odometry.velocityWrites;
    scheduler.cancel(follow);
    assertEquals(writes, sensors.odometry.velocityWrites);
    assertTrue(sensors.odometry.stopped);
    assertFalse(follow.succeeded());
  }

  @Test
  void missingPermissionOrPositionStopsWithoutSuccess() {
    scheduler.schedule(follow);
    tick();
    permitted.set(false);
    tick();
    assertTrue(sensors.odometry.stopped);
    assertFalse(follow.succeeded());
    permitted.set(true);
    scheduler.schedule(follow);
    tick();
    sensors.odometry.connected = false;
    tick();
    assertTrue(sensors.odometry.stopped);
    assertFalse(follow.succeeded());
  }

  @Test
  void bothWaypointCommandsUseTheSameStopToleranceAtTheLastPoint() {
    var joined = new PathfindThenFollowPath(bridge).withWaypoints(List.of(point(2), point(3)));
    follow.withStopTolerance(Centimeters.of(3), Degrees.of(4));
    joined.withStopTolerance(Centimeters.of(3), Degrees.of(4));
    for (var command : List.of(follow, joined)) {
      time = 0;
      drive.resetPose(Pose2d.ZERO);
      scheduler.schedule(command);
      tick();
      sample(2, 1);
      sample(2, 1.01);
      time = 1.5;
      drive.resetPose(new Pose2d(2.988, 0, Rotation2d.fromDegrees(3)));
      tick();
      assertTrue(scheduler.isRunning(command));
      sample(3.025, 1.61);
      assertFalse(scheduler.isScheduledOrRunning(command));
      assertTrue(sensors.odometry.stopped);
    }
    assertTrue(follow.succeeded());
    assertTrue(joined.succeeded());
  }

  @Test
  void bothWaypointCommandsRespectTheConfiguredStopDeadline() {
    var joined =
        new PathfindThenFollowPath(bridge)
            .withWaypoints(List.of(point(2), point(3)))
            .withHandoffDistance(.2)
            .withStopTimeout(.25);
    for (var command : List.of(follow.withStopTimeout(.25), joined)) {
      time = 0;
      drive.resetPose(Pose2d.ZERO);
      scheduler.schedule(command);
      tick();
      sample(2, 1);
      // 寻路到入口后，下一拍由点列跟随器从首点交接到末点。
      sample(2, 1.01);
      sample(3, 2);
      sample(3.04, 2.24);
      assertTrue(scheduler.isRunning(command));
      sample(3.04, 2.25);
      assertFalse(scheduler.isScheduledOrRunning(command), command.name());
      assertTrue(sensors.odometry.stopped);
    }
    assertFalse(follow.succeeded());
    assertFalse(joined.succeeded());
    assertThrows(IllegalStateException.class, () -> joined.withStopTimeout(3));
  }

  @Test
  void rollingPastTheEndDoesNotAuthorizeTheNextAction() {
    scheduler.schedule(follow);
    tick();
    sample(2, 1);
    sample(3, 2);
    sample(3.04, 2.05);
    sample(3.04, 4.1);
    assertTrue(sensors.odometry.stopped);
    assertFalse(follow.succeeded());
  }

  @Test
  void missingWaypointsCannotStartEvenWithoutPreview() {
    var direct = new FollowPath(bridge);
    var joined = new PathfindThenFollowPath(bridge);
    joined.recordPreview();
    joined.clearPreview();
    for (var command : List.of(direct, joined)) {
      scheduler.schedule(command);
      tick();
      assertFalse(scheduler.isScheduledOrRunning(command));
      assertTrue(sensors.odometry.stopped);
    }
    assertFalse(direct.succeeded());
    assertFalse(joined.succeeded());
    assertEquals(0, sensors.odometry.velocityWrites);
  }

  @Test
  void rejectAnEmptyRouteOrBlockedWaypointBeforeDriving() {
    assertThrows(
        IllegalArgumentException.class,
        () -> new PathfindThenFollowPath(bridge).withWaypoints(List.of()));
    assertThrows(
        IllegalArgumentException.class, () -> new FollowPath(bridge).withWaypoints(List.of()));
    obstacles.acceptObservation(new ObjectObservation(time, List.of(point(2).getTranslation())));
    bridge.updateDynamicObstacles();
    assertTrue(bridge.grid().isCellFree(Translation2d.ZERO));
    assertFalse(bridge.grid().isCellFree(point(2).getTranslation()));
    scheduler.schedule(follow);
    tick();
    assertEquals(0, sensors.odometry.velocityWrites);
    assertTrue(sensors.odometry.stopped);
    assertFalse(follow.succeeded());
  }
}
