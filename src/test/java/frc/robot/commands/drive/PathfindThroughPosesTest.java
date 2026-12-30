// 用原生条件、事件与分段交接检查实际调度过程。例子与三桩位置无关。
// 同一处反向回访、偏离和终点漂移都不能重放已经完成的任务。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.commandsv3.AutoBindings;
import com.pathplanner.lib.controllers.PathEvents;
import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.path.PathPlannerPath.PathNode;
import com.pathplanner.lib.path.Waypoint;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.field.NavigationFixture;
import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.util.Pair;

class PathfindThroughPosesTest extends DriveUtilityFixture {
  private static final PathConstraints LIMITS = new PathConstraints(2, 5, 10);
  private final Sensors sensors = new Sensors();
  private final AutoBindings bindings = new AutoBindings(scheduler);
  private final AtomicBoolean acquired = new AtomicBoolean();
  private final AtomicInteger entered = new AtomicInteger();
  private final PathNode first = node("A", 1, 0).withEventOnTarget("prepare");
  private final PathNode guide = node("B", 1.5, .5);
  private final PathNode end = node("C", 2, .5);
  private final PathPlannerPath route =
      PathPlannerPath.startAt(first)
          .withWaypoint(guide)
          .withCondition("newPiece")
          .withWaypoint(end)
          .build();
  private FieldNavigationGrid grid;
  private PathfindThroughPoses command;
  private double now;

  @BeforeEach
  void setup(@TempDir Path directory) throws IOException {
    startUtility(sensors);
    drive.resetPose(Pose2d.ZERO);
    grid = NavigationFixture.open(directory);
    useGrid(grid);
    bindings.registerCondition("newPiece", acquired::get);
    bindings
        .event("prepare")
        .onTrue(Command.noRequirements(cycle -> entered.incrementAndGet()).named("Prepare"));
    command = new PathfindThroughPoses(paths, route, bindings, () -> now);
  }

  private static PathNode node(String id, double x, double y) {
    var point = Waypoint.pose(new Translation2d(x, y), Rotation2d.ZERO, LIMITS);
    return new PathNode(id, point, EndTolerance.DEFAULT);
  }

  private void sample(double x, double y, double time) {
    drive.resetPose(new Pose2d(x, y, Rotation2d.ZERO));
    now = time;
    tick();
  }

  @Test
  void aDistanceHandoffOrUnconditionalPredicateDoesNotProvePhysicalArrival() {
    var simple = PathPlannerPath.startAt(first).withWaypoint(guide).build();
    var model = drive.robotConfig();
    var velocity = new ChassisVelocities();
    var nativeFollower =
        new PathFollower(
            simple,
            Pose2d.ZERO,
            velocity,
            ignored -> false,
            new PathEvents(ignored -> {}),
            paths.followerGains().orElseThrow(),
            .01,
            model.maxBrakingAcceleration(),
            model.moduleConfig,
            drive.driveModel().maxSteerRate());
    nativeFollower.calculate(new Pose2d(.96, .50, Rotation2d.ZERO), velocity);
    assertEquals("B", nativeFollower.targetNode().id());
    var early =
        new PathFollower(
            route,
            Pose2d.ZERO,
            velocity,
            ignored -> true,
            new PathEvents(ignored -> {}),
            paths.followerGains().orElseThrow(),
            .01,
            model.maxBrakingAcceleration(),
            model.moduleConfig,
            drive.driveModel().maxSteerRate());
    early.calculate(Pose2d.ZERO, velocity);
    assertEquals("B", early.targetNode().id());
    early.calculate(new Pose2d(1.5, .5, Rotation2d.ZERO), velocity);
    early.calculate(new Pose2d(2, .5, Rotation2d.ZERO), new ChassisVelocities(1, 0, 0));
    assertTrue(early.isFinished());
  }

  @Test
  void eventAndGuideDoNotCountAndFastEndNeedsFreshStability() {
    scheduler.schedule(command);
    tick();
    sample(.99, 0, .5);
    assertEquals(1, entered.get());
    assertEquals(0, command.passed());
    acquired.set(true);
    sample(1, 0, .55);
    assertEquals(1, command.passed());
    sample(1.5, .5, .9);
    assertEquals(1, command.passed());
    sensors.odometry.measuredVelocity.vx = 1;
    sample(2, .5, 1.2);
    sample(2, .5, 1.4);
    assertTrue(scheduler.isRunning(command));
    sensors.odometry.measuredVelocity.vx = 0;
    sample(2, .5, 1.5);
    sample(2.03, .5, 1.59);
    sample(2, .5, 1.7);
    sample(2, .5, 1.81);
    assertFalse(scheduler.isRunning(command));
    assertEquals(1, entered.get());
    assertEquals(1, command.passed());
    assertTrue(sensors.odometry.stopped);
  }

  @Test
  void blockedEntryToAuthoredPathCannotTriggerAnEvent() {
    var finder = grid.pathfinder();
    finder.setDynamicObstacles(
        List.of(new Pair<>(new Translation2d(.4, -.15), new Translation2d(.6, .15))),
        Translation2d.ZERO);
    scheduler.schedule(command);
    tick();
    assertFalse(scheduler.isRunning(command));
    assertEquals(0, command.passed());
    assertEquals(0, entered.get());
    assertEquals(0, sensors.odometry.velocityWrites);
    assertTrue(sensors.odometry.stopped);

    finder.setDynamicObstacles(List.of(), Translation2d.ZERO);
    scheduler.schedule(command);
    tick();
    sample(1, 0, .6);
    assertEquals(0, command.passed());
    acquired.set(true);
    tick();
    assertEquals(1, command.passed());
    assertEquals(1, entered.get());
    scheduler.cancel(command);
    assertTrue(sensors.odometry.stopped);
  }

  @Test
  void onlyAFreshPickupReleasesTheTaskAndLateralMotionDoesNotRepeatIt() {
    var pickupCount = new AtomicInteger(4);
    int before = pickupCount.get();
    var actions = new AtomicInteger();
    bindings.registerCondition("pickedUp", () -> acquired.get() && pickupCount.get() > before);
    bindings
        .event("transfer")
        .onTrue(Command.noRequirements(cycle -> actions.incrementAndGet()).named("Transfer"));
    var pickup =
        PathPlannerPath.startAt(first)
            .withWaypoint(guide.withEventOnTarget("transfer"))
            .withCondition("pickedUp")
            .withWaypoint(end)
            .build();
    var task = new PathfindThroughPoses(paths, pickup, bindings, () -> now);

    // 启动时就有旧的持有信号。准备事件和到达取物点都不能替代本次反馈。
    acquired.set(true);
    scheduler.schedule(task);
    tick();
    sample(1, 0, .5);
    assertEquals(1, entered.get());
    assertEquals(0, task.passed());
    assertEquals(0, actions.get());

    acquired.set(false);
    tick();
    pickupCount.incrementAndGet();
    acquired.set(true);
    sample(1, 0, .6);
    assertEquals(1, task.passed());
    assertEquals(1, actions.get());

    // 横推到当前斜段以外，原条件保持为真。重新接上后不能再次触发交接。
    sample(1.48, -.04, .8);
    assertTrue(scheduler.isRunning(task));
    sample(1.5, .5, 1.1);
    sample(2, .5, 1.5);
    assertTrue(scheduler.isRunning(task));
    sample(2, .5, 1.61);
    assertFalse(scheduler.isRunning(task));
    assertEquals(1, task.passed());
    assertEquals(1, entered.get());
    assertEquals(1, actions.get());
    assertTrue(sensors.odometry.stopped);
  }

  @Test
  void noEvidenceStopsAfterTwoSecondsAndRestartClearsTheCount() {
    scheduler.schedule(command);
    tick();
    sample(1, 0, .5);
    sample(1, 0, 2.499);
    assertTrue(scheduler.isRunning(command));
    sample(1, 0, 2.5);
    assertFalse(scheduler.isRunning(command));
    assertEquals(0, command.passed());
    assertTrue(sensors.odometry.stopped);
    acquired.set(true);
    scheduler.schedule(command);
    tick();
    assertEquals(1, command.passed());
    scheduler.cancel(command);
    acquired.set(false);
    scheduler.schedule(command);
    tick();
    assertEquals(0, command.passed());
  }

  @Test
  void eachDistinctConditionCanOnlyAdvanceOncePerTickEvenAtTheSamePosition() {
    var revisit =
        PathPlannerPath.startAt(first)
            .withWaypoint(node("return", 1, 0))
            .withCondition("newPiece")
            .withWaypoint(end)
            .withCondition("place")
            .build();
    var placed = new AtomicBoolean();
    bindings.registerCondition("place", placed::get);
    var alternate = new PathfindThroughPoses(paths, revisit, bindings, () -> now);
    acquired.set(true);
    scheduler.schedule(alternate);
    sample(1, 0, .5);
    assertEquals(1, alternate.passed());
    tick();
    assertEquals(1, alternate.passed());
    placed.set(true);
    tick();
    assertEquals(2, alternate.passed());
  }

  @Test
  void turningNearARequiredPoseKeepsTheAuthoredVelocityLimit() {
    var path =
        PathPlannerPath.startAt(first.withMaxVelocity(.8))
            .withWaypoint(end)
            .withCondition("newPiece")
            .build();
    var task = new PathfindThroughPoses(paths, path, bindings, () -> now);
    drive.resetPose(new Pose2d(.8, 0, Rotation2d.PI));
    scheduler.schedule(task);
    // 车辆朝反向，距目标只剩 20 cm。只看原生约束和输出，不靠预估转向时间改写速度。
    for (int i = 0; i < 20; i++) {
      now += .01;
      tick();
    }
    var speed = sensors.odometry.requestedVelocity;
    assertEquals(.8, Math.hypot(speed.vx, speed.vy), .02);
    assertEquals(0, task.passed());
  }

  @Test
  void planningHoldsStillAndCancellationOrLostPermissionRequiresAFreshStart() {
    var allowed = new AtomicBoolean(true);
    var points = List.of(new Pose2d(1, 0, Rotation2d.ZERO), new Pose2d(2, 0, Rotation2d.ZERO));
    var task = new PathfindThroughPoses(paths, points, () -> now).onlyWhile(allowed::get);
    scheduler.schedule(task);
    tick();
    assertTrue(sensors.odometry.stopped);
    assertEquals(0, sensors.odometry.velocityWrites);
    scheduler.cancel(task);
    assertFalse(scheduler.isRunning(task));

    scheduler.schedule(task);
    tick();
    allowed.set(false);
    tick();
    assertFalse(scheduler.isRunning(task));
    assertEquals(0, sensors.odometry.velocityWrites);
    allowed.set(true);
    scheduler.schedule(task);
    tick();
    tick();
    assertEquals(0, sensors.odometry.velocityWrites);
    tick();
    assertTrue(scheduler.isRunning(task));
    assertEquals(1, sensors.odometry.velocityWrites);
  }

  @Test
  void driftAfterAnInPlaceTurnRequiresAnotherStableInterval() {
    var goal = new Pose2d(0, 0, Rotation2d.fromDegrees(35));
    var task = new PathfindThroughPoses(paths, List.of(goal), () -> now);
    scheduler.schedule(task);
    tick();
    for (int i = 0; i < 20; i++) {
      tick();
    }
    assertTrue(sensors.odometry.requestedVelocity.omega > 0);
    assertEquals(0, task.passed());
    drive.resetPose(goal);
    tick();
    now = .09;
    drive.resetPose(new Pose2d(.04, 0, goal.getRotation()));
    tick();
    drive.resetPose(goal);
    now = .12;
    tick();
    assertTrue(scheduler.isRunning(task));
    now = .23;
    tick();
    assertFalse(scheduler.isRunning(task));
    assertTrue(sensors.odometry.stopped);
  }

  @Test
  void eachPassNeedsSimultaneousPositionHeadingAndMotion() {
    var first = new Pose2d(1, 0, Rotation2d.ZERO);
    var other = new Pose2d(2, 0, Rotation2d.ZERO);
    var task =
        new PathfindThroughPoses(paths, List.of(first, other, first), () -> now)
            .withWaypointSpeedLimit(.65)
            .withHandoffDistance(.2)
            .requireForwardMotion();
    scheduler.schedule(task);
    for (int i = 0; i < 35; i++) {
      tick();
    }
    assertEquals(.65, sensors.odometry.requestedVelocity.vx, .01);
    sample(.99, 0, .32);
    sensors.odometry.measuredVelocity.vx = -.4;
    sample(1, 0, .42);
    sensors.odometry.measuredVelocity.vx = .4;
    drive.resetPose(new Pose2d(1, 0, Rotation2d.fromDegrees(2)));
    tick();
    sample(1.1, 0, .45);
    assertEquals(0, task.passed());
    sample(1, 0, .47);
    assertEquals(1, task.passed());

    // 横推到原段外，不能补算经过，也不能重新追已完成的第一个目标。
    sample(1.3, .4, .60);
    assertEquals(1, task.passed());
    sample(2, 0, 1.1);
    assertEquals(2, task.passed());
    sensors.odometry.measuredVelocity.vx = 0;
    sample(1, 0, 1.8);
    sample(1, 0, 1.91);
    assertFalse(scheduler.isRunning(task));
    assertEquals(2, task.passed());
    assertTrue(sensors.odometry.stopped);
  }

  @Test
  void holonomicSidewaysMotionIsAllowedUnlessForwardIsRequested() {
    var side = new Pose2d(.8, 0, Rotation2d.fromDegrees(90));
    var task = new PathfindThroughPoses(paths, List.of(side, Pose2d.ZERO), () -> now);
    scheduler.schedule(task);
    tick();
    tick();
    tick();
    drive.resetPose(side);
    sensors.odometry.measuredVelocity.vy = 1;
    tick();
    assertEquals(1, task.passed());
  }

  @Test
  void anOccupiedWaypointOrUnreachableLaterLegCannotStartMotion() {
    var target = new Pose2d(1, 0, Rotation2d.ZERO);
    var task =
        new PathfindThroughPoses(
            paths, List.of(target, new Pose2d(3, 0, Rotation2d.ZERO)), () -> now);
    for (double x : List.of(1., 2.)) {
      grid.pathfinder()
          .setDynamicObstacles(
              List.of(new Pair<>(new Translation2d(x - .05, -4), new Translation2d(x + .05, 4))),
              Translation2d.ZERO);
      scheduler.schedule(task);
      tick();
      tick();
      assertFalse(scheduler.isRunning(task));
      assertTrue(sensors.odometry.stopped);
      assertEquals(0, sensors.odometry.velocityWrites);
    }
  }

  @Test
  void onlyWaypointListsAcceptCommandConstraintsBeforeUse() {
    assertThrows(
        IllegalArgumentException.class,
        () -> new PathfindThroughPoses(paths, List.of(), () -> now));
    assertThrows(IllegalStateException.class, () -> command.withWaypointSpeedLimit(.4));
    assertThrows(IllegalStateException.class, () -> command.withHandoffDistance(.2));
    assertThrows(IllegalStateException.class, command::requireForwardMotion);
    var task = new PathfindThroughPoses(paths, List.of(Pose2d.ZERO), () -> now);
    for (double value : new double[] {0, -1, Double.NaN, Double.POSITIVE_INFINITY}) {
      assertThrows(IllegalArgumentException.class, () -> task.withWaypointSpeedLimit(value));
      assertThrows(IllegalArgumentException.class, () -> task.withHandoffDistance(value));
    }
    task.recordPreview();
    task.clearPreview();
    assertThrows(IllegalStateException.class, () -> task.withWaypointSpeedLimit(.5));
    assertThrows(IllegalStateException.class, task::requireForwardMotion);
  }

  @Test
  void missingBindingsFailBeforeMotion() {
    var empty = new AutoBindings(scheduler);
    assertThrows(
        IllegalArgumentException.class,
        () -> new PathfindThroughPoses(paths, route, empty, () -> now));
    assertEquals(0, sensors.odometry.velocityWrites);
  }
}
