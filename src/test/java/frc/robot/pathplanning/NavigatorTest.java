// 用真实 v3 调度器控制等路、取消、跟随与终点停车的先后顺序。
// 只在测试侧喂入带时间的定位快照，确保命令不重置位姿或跳过准入。
package frc.robot.pathplanning;

import static frc.robot.pathplanning.execution.ExecutionLog.Source.AUTONOMOUS;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldDefinition;
import frc.robot.pathplanning.commands.PathfindToPose;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.planner.PathfindingRig;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PoseState.Quality;
import frc.robot.robotstate.PoseState.Snapshot;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.FakeDriveIO;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.hardware.hal.simulation.DriverStationDataJNI;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

class NavigatorTest {
  private static final Pose2d START = new Pose2d(15.1, 1.5, Rotation2d.ZERO);
  private static final Pose2d GOAL = new Pose2d(15.2, 4, Rotation2d.ZERO);

  private final Scheduler scheduler = Scheduler.getDefault();
  private final FakeDriveIO io = new FakeDriveIO();
  private final PoseState state = new PoseState(Timer::getTimestamp);
  private final PathfindingRig rig = new PathfindingRig();
  private double now;
  private Alliance side = Alliance.BLUE;
  private boolean precise = true;
  private ChassisVelocities speed = new ChassisVelocities();
  private Drive drive;
  private Navigator navigator;
  private PathfindToPose command;

  @BeforeAll
  static void init() {
    assertTrue(HAL.initialize());

    DriverStationBackend.observeUserProgramStarting();
  }

  @BeforeEach
  void setup() {
    scheduler.cancelAll();
    SimHooks.pauseTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    enable(true);
    drive =
        new Drive(io, DriveConfig.combatA(), RobotState::isDisabled, Timer::getTimestamp, state);
    var field = FieldDefinition.forWorld("practice").loadField();
    navigator = new Navigator(drive, state, field, rig.planner, () -> now);
    BooleanSupplier canRunPractice = () -> side == Alliance.BLUE && !RobotState.isFMSAttached();
    command = navigator.pathfindToPose(GOAL).logAs("map", AUTONOMOUS).onlyWhile(canRunPractice);
    tick(START, 0);
  }

  @Test
  void factoriesShareOnlyTheDriveAndKeepEachCommandsConditions() {
    var align = navigator.directDriveToPose(START);
    var back = navigator.pathfindToPose(GOAL).withManualOverride(() -> true);
    var points = new ArrayList<>(List.of(new Point(GOAL, true, 1, 1)));
    var blocked = navigator.pathfindThroughPoses(points).onlyWhile(() -> false);
    var allowed = navigator.pathfindThroughPoses(points);
    points.clear();

    for (var task : List.of(align, back, command, blocked, allowed)) {
      assertEquals(Set.of(drive), task.requirements());
    }
    assertNotSame(back, command);
    assertNotSame(blocked, allowed);
    start(back);
    assertStopped(back);
    start(blocked);
    assertStopped(blocked);
    assertEquals(0, rig.submitted);

    start(allowed);
    assertEquals(1, rig.submitted);
    assertEquals(GOAL.getTranslation(), rig.goal);
    scheduler.cancel(allowed);
    start(command);
    assertEquals(2, rig.submitted);
    scheduler.cancel(command);

    assertThrows(IllegalStateException.class, () -> command.onlyWhile(() -> false));
    assertThrows(IllegalStateException.class, () -> back.logAs("other", AUTONOMOUS));
    assertThrows(IllegalStateException.class, () -> allowed.log.setTask("other", AUTONOMOUS));
    assertThrows(IllegalStateException.class, () -> blocked.onGatePassed(number -> fail()));
    start(align);
    assertThrows(IllegalStateException.class, () -> align.withApproachMeters(.5));
  }

  @Test
  void manualOverrideBeforeDeliveryAndAfterRestartStopsInTheSameTick() {
    var override = new AtomicBoolean();
    var path = navigator.pathfindToPose(GOAL).withManualOverride(override::get);
    start(path);
    offerPath();
    override.set(true);
    tick(START, .01);
    assertStopped(path);
    assertEquals(0, io.velocityWrites);

    override.set(false);
    start(path);
    offerPath();
    tick(START, .02);
    assertEquals(1, io.velocityWrites);

    override.set(true);
    tick(START, .03);
    assertStopped(path);
    assertFalse(path.succeeded());
    assertEquals(1, io.velocityWrites);
  }

  @Test
  void unsolvedWaypointsStopWithoutSkippingOrNotifying() {
    var forward = new Point(GOAL, true, 1, 1);
    var backward = new Point(new Pose2d(GOAL.getTranslation(), Rotation2d.PI), true, 1, 1);
    var path = navigator.pathfindThroughPoses(List.of(forward, backward)).onGatePassed(i -> fail());
    start(path);
    for (int i = 1; i <= 2 && scheduler.isRunning(path); i++) {
      rig.offer(rig.start, rig.goal);
      tick(START, i * .01);
    }
    tick(START, 1);
    assertStopped(path);
    assertFalse(path.succeeded());
    assertEquals(0, io.velocityWrites);
  }

  @Test
  void aLongTrajectoryStillFollowsAndStopsAtItsGoal() {
    var slow = new Point(GOAL, true, .1, 1);
    var path = navigator.pathfindThroughPoses(List.of(slow));
    start(path);
    rig.offer(rig.start, rig.goal);
    var pose = START;
    for (int i = 1; i <= 3500 && scheduler.isRunning(path); i++) {
      pose = driveOneTick(pose, i);
    }
    assertTrue(now > 14);
    assertTrue(path.succeeded());
    assertStopped(path);
  }

  @Test
  void waypointRouteRechecksPermissionBeforeFirstVelocity() {
    var finish = new Point(GOAL, true, 1, 1);
    var path =
        navigator.pathfindThroughPoses(List.of(finish)).onlyWhile(() -> side == Alliance.BLUE);
    start(path);
    rig.offer(rig.start, rig.goal);
    tick(START, .01);
    tick(START, .02);
    assertTrue(scheduler.isRunning(path));
    assertEquals(0, io.velocityWrites);

    side = Alliance.RED;
    tick(START, .03);
    assertStopped(path);
    assertEquals(0, io.velocityWrites);

    side = Alliance.BLUE;
    start(path);
    rig.offer(rig.start, rig.goal);
    tick(START, .01);
    tick(START, .02);
    assertEquals(0, io.velocityWrites);
    tick(START, .03);
    assertEquals(1, io.velocityWrites);
  }

  @Test
  void reportsEachGateOnceWithoutStoppingAtPasses() {
    var first = new Point(new Pose2d(15.1, 2.5, Rotation2d.ZERO), true, 2, 2);
    var pass = new Point(new Pose2d(15.1, 3.2, Rotation2d.ZERO), false, 2, 2);
    var route = List.of(first, pass, new Point(GOAL, true, 2, 2));
    var path =
        navigator
            .pathfindThroughPoses(route)
            .logAs("gates", AUTONOMOUS)
            .onlyWhile(() -> side == Alliance.BLUE);

    var passed = new ArrayList<Integer>();
    path.onGatePassed(passed::add);
    start(path);
    var position = START;

    int delivered = 0;

    for (int i = 1; i <= 3500 && scheduler.isRunning(path); i++) {
      if (rig.submitted > delivered) {
        rig.offer(rig.start, rig.goal);
        delivered++;
      }

      position = driveOneTick(position, i);

      if (!passed.isEmpty() && passed.size() < route.size()) {
        assertFalse(io.stopped);
      }
    }

    assertEquals(route.size(), delivered);
    assertEquals(List.of(1, 2, 3), passed);
    assertTrue(position.getTranslation().getDistance(GOAL.getTranslation()) < .03);
    assertStopped(path);
    assertTrue(path.succeeded());

    speed = new ChassisVelocities();
    start(path);
    assertTrue(scheduler.isRunning(path));
    assertFalse(path.succeeded());
    scheduler.cancel(path);
    assertStopped(path);
    assertFalse(path.succeeded());
  }

  @Test
  void turnsBothWaysAndCrossesTheAngleWrapWhilePassingThroughPoses() {
    var route =
        List.of(
            new Point(new Pose2d(3, 2.5, Rotation2d.fromDegrees(95)), true, 1.6, 3),
            new Point(new Pose2d(2, 3.4, Rotation2d.fromDegrees(170)), true, 1.6, 3),
            new Point(new Pose2d(2, 4.6, Rotation2d.fromDegrees(-155)), true, 1.6, 3),
            new Point(new Pose2d(3.4, 5.3, Rotation2d.fromDegrees(140)), true, 1.6, 3));
    var crossings = new ArrayList<Integer>();
    var path =
        navigator
            .pathfindThroughPoses(route)
            .onGatePassed(
                number -> {
                  var pose = state.getPose();
                  var target = route.get(number - 1).pose();
                  assertTrue(
                      pose.getTranslation().getDistance(target.getTranslation()) <= .10,
                      pose.toString());
                  assertEquals(0, pose.getRotation().minus(target.getRotation()).getDegrees(), 1.5);
                  crossings.add(number);
                });
    var pose = new Pose2d(4.1, 1.5, Rotation2d.ZERO);
    start(path, pose);

    for (int i = 1; i <= 3500 && scheduler.isRunning(path); i++) {
      if (i <= route.size()) {
        rig.offer(rig.start, rig.goal);
      }

      pose = driveOneTick(pose, i);
    }

    assertEquals(List.of(1, 2, 3, 4), crossings, pose.toString());
    assertTrue(path.succeeded());
    assertStopped(path);
  }

  private static void enable(boolean enabled) {
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void close() {
    scheduler.cancelAll();
    drive.close();
    enable(false);
    SimHooks.resumeTiming();
  }

  // 理想底盘在下一拍按本拍请求移动，位置和车头始终来自同一帧。
  private Pose2d driveOneTick(Pose2d pose, int step) {
    tick(pose, step * .01);
    speed = io.requestedVelocity;
    return pose.plus(new Twist2d(speed.vx * .01, speed.vy * .01, speed.omega * .01).exp());
  }

  private void tick(Pose2d pose, double seconds) {
    SimHooks.stepTiming(.01);
    drive.readInputs();
    drive.publishState();
    now = seconds;
    state.accept(
        new Snapshot(pose, speed, Timer.getTimestamp(), true, precise, pose, Quality.VISION));
    navigator.readInputs();
    scheduler.run();

    assertSame(pose, state.getPose(), "命令不可重置定位");
  }

  private void start(Command task) {
    start(task, START);
  }

  private void start(Command task, Pose2d pose) {
    tick(pose, 0);
    scheduler.schedule(task);
    tick(pose, 0);
  }

  private void assertStopped(Command task) {
    assertFalse(scheduler.isRunning(task));
    assertTrue(io.stopped);
    assertEquals(0, Math.hypot(io.requestedVelocity.vx, io.requestedVelocity.vy));
    assertEquals(0, io.requestedVelocity.omega);
  }

  @Test
  void practiceAutoRejectsUnsafeStartsAndCancelsOnStationLoss() {
    try {
      DriverStationSim.setEStop(true);
      enable(false);

      start(command);
      assertFalse(scheduler.isRunning(command));
      assertEquals(0, rig.submitted);
      assertEquals(0, io.velocityWrites);

      DriverStationSim.setEStop(false);
      DriverStationSim.setFmsAttached(true);
      enable(true);

      start(command);
      assertStopped(command);

      assertEquals(0, rig.submitted);

      var blueOnly = navigator.pathfindToPose(GOAL).onlyWhile(() -> side == Alliance.BLUE);
      start(blueOnly);
      assertTrue(scheduler.isRunning(blueOnly));
      assertEquals(1, rig.submitted);
      scheduler.cancel(blueOnly);

      DriverStationSim.setFmsAttached(false);
      enable(true);
      start(command);
      offerPath();
      int before = io.velocityWrites;
      DriverStationSim.setFmsAttached(true);
      enable(true);
      tick(START, .02);

      assertStopped(command);
      assertEquals(before, io.velocityWrites);

      DriverStationSim.setFmsAttached(false);
      enable(true);
      start(command);
      offerPath();
      before = io.velocityWrites;

      // HAL 发包时会重连。像整车场景一样，在最后一包后断站，由调度器取消。
      DriverStationDataJNI.notifyNewData();
      DriverStationSim.setDsAttached(false);
      DriverStationBackend.refreshData();
      tick(START, .02);
      assertStopped(command);

      assertEquals(before, io.velocityWrites);
    } finally {
      DriverStationSim.setEStop(false);
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setDsAttached(true);
      enable(false);
    }
  }

  @Test
  void invalidInputsAndMovingStartsNeverSubmit() {
    // 联盟、失视和禁行起点由整车场景从驾驶站入口验证。
    speed = new ChassisVelocities(Double.NaN, 0, 0);
    start(command);
    assertStopped(command);

    speed = new ChassisVelocities(.09, .09, 0);
    start(command);
    assertStopped(command);

    speed = new ChassisVelocities(0, 0, .121);
    start(command);
    assertStopped(command);

    speed = new ChassisVelocities(.10, 0, .12);

    assertEquals(0, rig.submitted);

    var blocked = new Pose2d(13.5, 4, Rotation2d.ZERO);
    var blockedPath = navigator.pathfindToPose(blocked).logAs("blocked", AUTONOMOUS);
    start(blockedPath);
    assertStopped(blockedPath);

    var emptyPath =
        navigator
            .pathfindThroughPoses(List.of())
            .logAs("missing", AUTONOMOUS)
            .onlyWhile(() -> side == Alliance.BLUE);
    start(emptyPath);
    assertStopped(emptyPath);

    var badGate = new Point(blocked, false, 2, 2);
    var finish = new Point(GOAL, true, 2, 2);
    var path =
        navigator
            .pathfindThroughPoses(List.of(badGate, finish))
            .logAs("blocked gate", AUTONOMOUS)
            .onlyWhile(() -> side == Alliance.BLUE);
    start(path);
    assertStopped(path);

    assertEquals(0, rig.submitted);

    start(command);

    assertEquals(1, rig.submitted);
    assertTrue(io.stopped);
  }

  private void offerPath() {
    rig.offer(
        START.getTranslation(),
        new Translation2d(15.1, 2.1),
        new Translation2d(15.1, 2.7),
        new Translation2d(15.15, 3.4),
        GOAL.getTranslation());
  }

  @Test
  void retriesInvalidTimingAndDrivesOnTheNextCandidateWithoutResubmitting() {
    start(command);
    // 两点间没有加速节点。两端速度都为零时原生轨迹给出重复时间戳。
    rig.offer(START.getTranslation(), GOAL.getTranslation());
    tick(START, .5);

    assertTrue(scheduler.isRunning(command));
    assertTrue(io.stopped);
    assertEquals(0, io.velocityWrites);

    offerPath();
    tick(START, .99);

    assertEquals(1, rig.submitted);
    assertEquals(1, io.velocityWrites);
    assertFalse(io.stopped);
  }

  @Test
  void invalidTimingDoesNotExtendTheSearchDeadline() {
    start(command);
    rig.offer(START.getTranslation(), GOAL.getTranslation());
    tick(START, .95);
    assertTrue(scheduler.isRunning(command));
    tick(START, 1);

    assertStopped(command);
    assertEquals(1, rig.submitted);
    assertEquals(0, io.velocityWrites);
  }

  @Test
  void missingOrLateInputTimesOutWithoutDirectFallback() {
    start(command);
    tick(START, .999);

    assertTrue(io.stopped);

    offerPath();
    tick(START, 1);
    assertStopped(command);
    int reads = rig.reads;
    tick(START, 1.2);

    assertEquals(reads, rig.reads);
  }

  @Test
  void cancellationBeatsAResultDeliveredInTheSameCycle() {
    command.log.recordPreview();

    start(command);
    offerPath();
    navigator.readInputs();
    scheduler.cancel(command);
    tick(START, .01);
    assertStopped(command);

    assertEquals(1, rig.reads);

    start(command);
    tick(START, .02);

    assertTrue(io.stopped);
    assertEquals(2, rig.submitted);

    enable(false);
    tick(START, .03);
    assertStopped(command);
    enable(true);
    tick(START, .04);

    assertFalse(scheduler.isRunning(command));
    assertEquals(2, rig.submitted);
  }

  @Test
  void checksAllianceAndLocalizationBeforeActingOnAPendingCandidate() {
    start(command);
    offerPath();
    int before = io.velocityWrites;
    side = Alliance.RED;
    tick(START, .02);

    assertEquals(before, io.velocityWrites);

    assertStopped(command);
    side = Alliance.BLUE;
    start(command);
    offerPath();
    tick(START, .02);

    assertFalse(io.stopped);
    assertEquals(before + 1, io.velocityWrites);

    precise = false;
    tick(START, .03);
    assertStopped(command);
  }

  @Test
  void invalidMovementOrExcessiveTrackingErrorStopsImmediately() {
    start(command);
    tick(new Pose2d(13.5, 4, Rotation2d.ZERO), .01);
    assertStopped(command);
    start(command);
    offerPath();
    tick(START, .02);
    tick(new Pose2d(15.1, 1.8, Rotation2d.ZERO), .03);
    assertStopped(command);
  }

  @Test
  void pathfindingAlwaysWaitsForASearchEvenCloseToTheGoal() {
    var near = new Pose2d(15.2, 3.61, Rotation2d.ZERO);
    start(command, near);

    assertEquals(1, rig.submitted);
    assertTrue(io.stopped);

    tick(near, 1.0);
    assertStopped(command);
  }
}
