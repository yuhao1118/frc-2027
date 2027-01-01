// 在真实调度器里给出独立的车位、速度与障碍。原生搜索器和跟随器不替换。
// 连续观察请求次数、停车和本次成功，覆盖解除占用、失准、取消与超时。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.field.NavigationFixture;
import frc.robot.pathplanning.PathPlannerBridge;
import frc.robot.robotstate.ObstacleState.Snapshot;
import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.Timer;
import org.wpilib.util.Pair;

class PathfindToPoseTest extends DriveUtilityFixture {
  private static final Pose2d START = new Pose2d(-5, -2, Rotation2d.fromDegrees(37));
  private static final Pose2d GOAL = new Pose2d(-4, -2, Rotation2d.fromDegrees(37));
  private final Sensors sensors = new Sensors();
  private final AtomicBoolean permitted = new AtomicBoolean(true);
  private final AtomicBoolean override = new AtomicBoolean();
  private FieldNavigationGrid grid;
  private PathfindToPose command;

  @BeforeEach
  void setup(@TempDir Path directory) throws IOException {
    startUtility(sensors);
    drive.resetPose(START);
    grid = NavigationFixture.open(directory);
    useGrid(grid);
    command =
        new PathfindToPose(bridge)
            .withGoalPose(GOAL)
            .onlyWhile(permitted::get)
            .withManualOverride(override::get);
  }

  @Test
  void liveGoalUsesSeparateArrivalAndParkingLimits() {
    var target = new AtomicReference<>(Optional.of(GOAL));
    command
        .withGoalPose(target::get)
        .withEndTolerance(new EndTolerance(.010, Math.toRadians(1.5)))
        .withStopTolerance(new EndTolerance(.020, Math.toRadians(2)));
    start();
    sample(new Pose2d(-4.008, -2, GOAL.getRotation()), .40);
    target.set(Optional.of(new Pose2d(-4.007, -2, GOAL.getRotation())));
    sample(new Pose2d(-4.015, -2, Rotation2d.fromDegrees(35.2)), .52);
    stopped(true);

    target.set(Optional.of(GOAL));
    start();
    sample(GOAL, .8);
    target.set(Optional.of(new Pose2d(-4.007, -2, GOAL.getRotation())));
    sample(GOAL, .85);
    target.set(Optional.of(new Pose2d(-4.011, -2, GOAL.getRotation())));
    sample(GOAL, .91);
    stopped(false);
  }

  @Test
  void tracksOnePosePerTickWhileTheSharedGridChanges() {
    var target = new AtomicReference<>(Optional.of(GOAL));
    var samples = new AtomicInteger();
    command =
        new PathfindToPose(bridge)
            .withGoalPose(
                () -> {
                  samples.incrementAndGet();
                  return target.get();
                });
    assertEquals(0, samples.get());
    command.recordPreview();
    assertEquals(1, samples.get());
    samples.set(0);
    start();
    assertEquals(1, samples.get());

    // 原终点到达当拍改变目标，并让对手挡住通往新终点的直线。
    var next = new Pose2d(2, -2, GOAL.getRotation());
    target.set(Optional.of(next));
    drive.resetPose(GOAL);
    obstacles.accept(new Snapshot(Timer.getTimestamp(), List.of(new Translation2d(-1, -2))));
    bridge.updateDynamicObstacles();
    for (int i = 0; i < 25; i++) {
      tick();
    }
    assertEquals(26, samples.get());
    assertTrue(scheduler.isRunning(command));
    assertFalse(grid.pathfinder().isNewPathAvailable());
    var detour = sensors.odometry.requestedVelocity.toFieldRelative(GOAL.getRotation());
    assertTrue(detour.vy > 0);

    obstacles.accept(Snapshot.EMPTY);
    bridge.updateDynamicObstacles();
    sample(GOAL, .4);
    // 坐标相同、只改朝向，也不能在旧朝向开始停稳确认。
    var turned = new Pose2d(next.getTranslation(), Rotation2d.fromDegrees(100));
    target.set(Optional.of(turned));
    sample(next, .5);
    sample(next, .61);
    assertTrue(scheduler.isRunning(command));
    sample(turned, .7);
    assertFalse(command.succeeded());
    sample(turned, .81);
    stopped(true);
    assertEquals(31, samples.get());
  }

  @Test
  void missingOrInvalidTargetStopsWithoutReusingAnEarlierRun() {
    var target = new AtomicReference<Optional<Pose2d>>(Optional.empty());
    command = new PathfindToPose(bridge).withGoalPose(target::get);
    start();
    stopped(false);
    assertEquals(0, sensors.odometry.movingWrites);

    for (var invalid :
        List.of(Optional.<Pose2d>empty(), Optional.of(new Pose2d(50, 0, Rotation2d.ZERO)))) {
      target.set(Optional.of(GOAL));
      start();
      assertTrue(scheduler.isRunning(command));
      int writes = sensors.odometry.movingWrites;
      target.set(invalid);
      tick();
      stopped(false);
      assertEquals(writes, sensors.odometry.movingWrites);
    }

    target.set(Optional.of(GOAL));
    start();
    sample(GOAL, .4);
    target.set(Optional.of(START));
    sample(GOAL, .55);
    stopped(false);
    target.set(Optional.of(GOAL));
    start();
    target.set(Optional.empty());
    sample(GOAL, .7);
    stopped(false);
  }

  @Test
  void visionUpdatesTheSharedGridWhileIdleAndSurvivesRejectionAndCancellation() {
    obstacles.accept(new Snapshot(Timer.getTimestamp(), List.of(START.getTranslation())));
    bridge.updateDynamicObstacles();
    assertFalse(grid.isCellFree(START.getTranslation()));
    start();
    stopped(false);
    assertFalse(grid.isCellFree(START.getTranslation()));

    var blocked = new Translation2d(-2.2, -2);
    obstacles.accept(new Snapshot(Timer.getTimestamp(), List.of(blocked)));
    bridge.updateDynamicObstacles();
    assertTrue(grid.isCellFree(START.getTranslation()));
    start();
    assertTrue(scheduler.isRunning(command));
    scheduler.cancel(command);
    stopped(false);
    assertFalse(grid.isCellFree(blocked));

    obstacles.accept(Snapshot.EMPTY);
    bridge.updateDynamicObstacles();
    assertTrue(grid.isCellFree(blocked));
  }

  @Test
  void speedLimitIsFixedAtPreviewAndSurvivesRestart() {
    var constraints = bridge.constraintsForSpeed(.45);
    command.withPathConstraints(constraints).recordPreview();
    command.clearPreview();
    assertThrows(IllegalStateException.class, () -> command.withGoalPose(START));
    assertThrows(IllegalStateException.class, () -> command.withGoalPose(Optional::empty));
    assertThrows(IllegalStateException.class, () -> command.withEndTolerance(EndTolerance.DEFAULT));
    assertThrows(
        IllegalStateException.class, () -> command.withStopTolerance(EndTolerance.DEFAULT));
    assertThrows(
        IllegalStateException.class,
        () -> command.withPathConstraints(bridge.constraintsForSpeed(1)));

    for (int run = 0; run < 2; run++) {
      start();
      for (int i = 0; i < 40; i++) {
        tick();
      }
      var speed = sensors.odometry.requestedVelocity;
      assertEquals(.45, Math.hypot(speed.vx, speed.vy), .015);
      scheduler.cancel(command);
      stopped(false);
    }
  }

  private void start() {
    scheduler.schedule(command);
    tick();
  }

  private void sample(Pose2d position, double seconds) {
    time = seconds;
    drive.resetPose(position);
    tick();
  }

  private void stopped(boolean success) {
    assertFalse(scheduler.isScheduledOrRunning(command));
    assertTrue(sensors.odometry.stopped);
    assertEquals(success, command.succeeded());
  }

  private Pose2d occupyGoal() {
    var finder = grid.pathfinder();
    finder.setDynamicObstacles(
        List.of(new Pair<>(new Translation2d(-4.05, -2.05), new Translation2d(-3.95, -1.95))),
        START.getTranslation());
    finder.setStartPosition(START.getTranslation());
    finder.setGoalPosition(GOAL.getTranslation());
    var limits = bridge.pathConstraints();
    var path =
        finder.getPathUpdate(
            START.getTranslation(),
            null,
            null,
            limits,
            GOAL.getRotation(),
            PathPlannerBridge.FOLLOWER_TOLERANCE);
    var end = path.nodes().getLast().waypoint();
    assertEquals(.20, end.position().getDistance(GOAL.getTranslation()), 1e-9);
    assertEquals(GOAL.getRotation(), end.rotation());
    assertFalse(finder.isNewPathAvailable());
    assertNull(
        finder.getPathUpdate(
            START.getTranslation(),
            null,
            null,
            limits,
            GOAL.getRotation(),
            PathPlannerBridge.FOLLOWER_TOLERANCE));
    return new Pose2d(end.position(), end.rotation());
  }

  @Test
  void safeNeighborCanFinishNavigationButCancellationCannotReuseSuccess() {
    var neighbor = occupyGoal();
    assertEquals(Set.of(drive), command.requirements());
    start();
    assertFalse(grid.pathfinder().isNewPathAvailable());
    sample(neighbor, .5);
    sample(neighbor, .599);
    assertFalse(command.succeeded());
    sample(neighbor, .601);
    stopped(true);

    start();
    assertFalse(command.succeeded());
    scheduler.cancel(command);
    stopped(false);
  }

  @Test
  void clearingTheGoalDuringMotionUsesTheOriginalRequest() {
    var neighbor = occupyGoal();
    start();
    grid.pathfinder().setDynamicObstacles(List.of(), START.getTranslation());
    assertTrue(grid.pathfinder().isNewPathAvailable());
    sample(neighbor, .61);
    assertFalse(grid.pathfinder().isNewPathAvailable());
    assertTrue(scheduler.isRunning(command));
    assertFalse(command.succeeded());
    sample(GOAL, .9);
    sample(GOAL, 1.01);
    stopped(true);
  }

  @Test
  void clearingTheGoalAfterNativeStopDoesNotLaunchAnotherSearch() {
    var neighbor = occupyGoal();
    start();
    sample(neighbor, .5);
    grid.pathfinder().setDynamicObstacles(List.of(), neighbor.getTranslation());
    sample(neighbor, .61);
    stopped(true);
    assertTrue(grid.pathfinder().isNewPathAvailable());
  }

  @Test
  void occupiedStartAndUnreachableGoalDoNotSendVelocity() {
    var wall = new Pair<>(new Translation2d(-4.5, -4), new Translation2d(-4.4, 4));
    grid.pathfinder().setDynamicObstacles(List.of(wall), START.getTranslation());
    start();
    stopped(false);
    drive.resetPose(new Pose2d(-4.4, -2, Rotation2d.ZERO));
    start();
    stopped(false);
    assertEquals(0, sensors.odometry.movingWrites);
  }

  @Test
  void noRouteWhenTheNearestFreeCellIsAcrossAWall() {
    var wall = new Pair<>(new Translation2d(-4.4, -4), new Translation2d(-4, 4));
    grid.pathfinder().setDynamicObstacles(List.of(wall), START.getTranslation());
    start();
    stopped(false);
    assertEquals(0, sensors.odometry.movingWrites);
  }

  @Test
  void emergencyStopCannotReuseSuccessFromARecoveredRun() {
    start();
    var displaced = new Pose2d(-4.8, -1.65, GOAL.getRotation());
    sample(displaced, .32);
    assertTrue(scheduler.isRunning(command));
    assertFalse(command.succeeded());
    sample(GOAL, .95);
    sample(GOAL, 1.06);
    stopped(true);

    drive.resetPose(START);
    start();
    assertTrue(scheduler.isRunning(command));
    assertFalse(command.succeeded());
    int writes = sensors.odometry.movingWrites;
    try {
      DriverStationSim.setEStop(true);
      DriverStationSim.notifyNewData();
      tick();
      stopped(false);
      assertEquals(writes, sensors.odometry.movingWrites);
    } finally {
      DriverStationSim.setEStop(false);
      DriverStationSim.notifyNewData();
    }
  }

  @Test
  void missingGoalCannotStartWithOrWithoutPreview() {
    command = new PathfindToPose(bridge);
    start();
    stopped(false);
    command.recordPreview();
    command.clearPreview();
    start();
    stopped(false);
    assertEquals(0, sensors.odometry.velocityWrites);
  }

  @Test
  void malformedGoalsDoNotReachThePlanner() {
    for (double x : new double[] {Double.NaN, Double.NEGATIVE_INFINITY, -9}) {
      command = new PathfindToPose(bridge).withGoalPose(new Pose2d(x, -2, Rotation2d.ZERO));
      start();
      stopped(false);
    }
    assertEquals(0, sensors.odometry.movingWrites);
  }

  @Test
  void noMeasuredMotionForTwoSecondsStopsTheCommand() {
    command.withStopTimeout(3.0);
    start();
    for (int i = 0; i < 195; i++) {
      tick();
    }
    assertTrue(scheduler.isRunning(command));
    for (int i = 0; i < 10; i++) {
      tick();
    }
    stopped(false);
  }

  @Test
  void brakingInsideTheParkingWindowLeavesRoomForDrift() {
    start();
    var edge = new Pose2d(-4.009, -2, GOAL.getRotation());
    sample(edge, .40);
    sample(edge, .52);
    assertTrue(scheduler.isRunning(command));

    sample(new Pose2d(-4.004, -2, GOAL.getRotation()), .55);
    sample(edge, .64);
    assertFalse(command.succeeded());
    sample(edge, .66);
    stopped(true);
  }

  @Test
  void fastEntryDriftAndPredictedAngleAllBreakStability() {
    start();
    sensors.odometry.measuredVelocity = new ChassisVelocities(1, 0, 0);
    sample(GOAL, .4);
    sample(GOAL, .6);
    assertFalse(command.succeeded());
    sensors.odometry.measuredVelocity = new ChassisVelocities();
    sample(GOAL, .61);
    sample(new Pose2d(-4.02, -2, GOAL.getRotation()), .709);
    assertFalse(sensors.odometry.stopped);
    sample(GOAL, .72);
    sensors.odometry.measuredVelocity.omega = -.1;
    sample(new Pose2d(-4, -2, Rotation2d.fromDegrees(35.8)), .81);
    sensors.odometry.measuredVelocity.omega = 0;
    sample(GOAL, .82);
    sample(GOAL, .919);
    assertFalse(command.succeeded());
    sample(GOAL, .921);
    stopped(true);
  }

  @Test
  void stopTimeoutAppliesOnlyAfterNativeArrivalAndLocksAtPreview() {
    for (double invalid : new double[] {0, -1, Double.NaN, Double.POSITIVE_INFINITY}) {
      assertThrows(IllegalArgumentException.class, () -> command.withStopTimeout(invalid));
    }
    command.withStopTimeout(3.0).recordPreview();
    command.clearPreview();
    assertThrows(IllegalStateException.class, () -> command.withStopTimeout(1));

    start();
    sample(GOAL, 1.0);
    int writes = sensors.odometry.movingWrites;
    sample(new Pose2d(-4.04, -2, GOAL.getRotation()), 1.05);
    sample(GOAL, 3.1);
    assertTrue(scheduler.isRunning(command));
    sample(GOAL, 3.21);
    stopped(true);
    assertEquals(writes, sensors.odometry.movingWrites);
  }

  @Test
  void terminalDeadlineDoesNotSlideWithRepeatedEntries() {
    start();
    sample(GOAL, .5);
    var outside = new Pose2d(-4.04, -2, GOAL.getRotation());
    sample(outside, .59);
    sample(GOAL, 1.5);
    sample(outside, 1.59);
    sample(GOAL, 2.45);
    sample(outside, 2.5);
    stopped(false);
  }

  @Test
  void sameLocationTurnsThenStopsAndPermitsNoMotionAfterLossOfControl() {
    drive.resetPose(new Pose2d(GOAL.getTranslation(), Rotation2d.ZERO));
    start();
    for (int i = 0; i < 12; i++) {
      tick();
    }
    assertTrue(sensors.odometry.requestedVelocity.omega > 0);
    assertEquals(0, sensors.odometry.requestedVelocity.vx, 1e-8);
    int writes = sensors.odometry.movingWrites;
    override.set(true);
    tick();
    stopped(false);
    override.set(false);
    permitted.set(false);
    start();
    stopped(false);
    assertEquals(writes, sensors.odometry.movingWrites);
  }

  @Test
  void movingStartsAndInvalidLocalizationNeverIssueAnotherRequest() {
    sensors.odometry.measuredVelocity.vx = .12;
    start();
    stopped(false);
    sensors.odometry.measuredVelocity.vx = 0;
    start();
    assertTrue(scheduler.isRunning(command));
    int writes = sensors.odometry.movingWrites;
    sensors.odometry.connected = false;
    tick();
    stopped(false);
    assertEquals(writes, sensors.odometry.movingWrites);
  }
}
