// 用原生条件、事件与分段交接检查实际调度过程。例子与三桩位置无关。
// 同一处反向回访、临时绕障和终点漂移都不能重放已经完成的任务。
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
    bindings.registerCondition("newPiece", acquired::get);
    bindings
        .event("prepare")
        .onTrue(Command.noRequirements(cycle -> entered.incrementAndGet()).named("Prepare"));
    command = new PathfindThroughPoses(drive, pose, grid, route, bindings, () -> now);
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
            drive.followerGains().orElseThrow(),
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
            drive.followerGains().orElseThrow(),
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
  void bypassDoesNotReleaseAPendingVisitAndTheOriginalEventOnlyRunsOnce() {
    var finder = grid.pathfinder();
    finder.setDynamicObstacles(
        List.of(new Pair<>(new Translation2d(.4, -.15), new Translation2d(.6, .15))),
        Translation2d.ZERO);
    scheduler.schedule(command);
    tick();
    acquired.set(true);
    sample(0, .04, .1);
    assertEquals(0, command.passed());
    assertEquals(1, entered.get());
    finder.setDynamicObstacles(List.of(), new Translation2d(0, .04));
    acquired.set(false);
    sample(1, 0, .6);
    assertTrue(scheduler.isRunning(command));
    assertEquals(0, command.passed());
    acquired.set(true);
    tick();
    assertEquals(1, command.passed());
    assertEquals(1, entered.get());
    scheduler.cancel(command);
    assertTrue(sensors.odometry.stopped);
  }

  @Test
  void onlyAFreshPickupReleasesTheTaskAndRejoiningDoesNotRepeatIt() {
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
    var task = new PathfindThroughPoses(drive, pose, grid, pickup, bindings, () -> now);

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
    var alternate = new PathfindThroughPoses(drive, pose, grid, revisit, bindings, () -> now);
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
  void fixedHeadingChangesUseTravelAndRobotLimitsWithoutChangingTheAuthoredRoute() {
    var turn =
        new PathNode(
            "turn",
            Waypoint.pose(new Translation2d(0, .7), Rotation2d.PI, LIMITS),
            EndTolerance.DEFAULT);
    var course =
        PathPlannerPath.startAt(first)
            .withWaypoint(guide.withMaxVelocity(.15))
            .withCondition("newPiece")
            .withWaypoint(turn)
            .build()
            .withAllianceFlipping(true);
    var close = PathfindThroughPoses.forStart(course, new Pose2d(.8, .1, Rotation2d.PI), 5);
    var far = PathfindThroughPoses.forStart(course, new Pose2d(-10, .1, Rotation2d.PI), 5);
    var straight = PathfindThroughPoses.forStart(course, Pose2d.ZERO, 5);
    var quicker = PathfindThroughPoses.forStart(course, new Pose2d(.8, .1, Rotation2d.PI), 8);
    double speed = close.root().waypoint().constraints().maxVelocityMPS();
    assertTrue(speed > 0 && speed < quicker.root().waypoint().constraints().maxVelocityMPS());
    assertEquals(LIMITS, straight.root().waypoint().constraints());
    assertEquals(LIMITS, far.root().waypoint().constraints());
    assertEquals(.15, close.node("B").waypoint().constraints().maxVelocityMPS());
    assertTrue(
        close.node("turn").waypoint().constraints().maxVelocityMPS() < LIMITS.maxVelocityMPS());
    assertEquals(first.waypoint().events(), close.root().waypoint().events());
    assertEquals(course.branches(), close.branches());
    assertTrue(close.allowsAllianceFlipping());
    assertEquals(LIMITS, course.node("turn").waypoint().constraints());
  }

  @Test
  void noExtraLimitForAnInPlaceTurnOrAPureDistancePath() {
    var origin = new Pose2d(1, 0, Rotation2d.PI);
    var course = PathfindThroughPoses.forStart(route, origin, 5);
    assertEquals(LIMITS, course.root().waypoint().constraints());
    var distance = PathPlannerPath.startAt(first).withWaypoint(end).build();
    assertSame(
        distance, PathfindThroughPoses.forStart(distance, new Pose2d(0, 0, Rotation2d.PI), 5));
    var locked = first.withConstraints(new PathConstraints(2, 0, 0));
    var impossible =
        PathPlannerPath.startAt(locked).withWaypoint(end).withCondition("newPiece").build();
    var held = PathfindThroughPoses.forStart(impossible, new Pose2d(0, 0, Rotation2d.PI), 5);
    assertEquals(0, held.root().waypoint().constraints().maxVelocityMPS());
  }

  @Test
  void missingBindingsFailBeforeMotion() {
    var empty = new AutoBindings(scheduler);
    assertThrows(
        IllegalArgumentException.class,
        () -> new PathfindThroughPoses(drive, pose, grid, route, empty, () -> now));
    assertEquals(0, sensors.odometry.velocityWrites);
  }
}
