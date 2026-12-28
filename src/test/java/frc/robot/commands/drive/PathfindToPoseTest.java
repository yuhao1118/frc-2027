// 用真实 v3 调度器控制等路、取消、跟随与终点停车的先后顺序。
// 只在测试侧喂入带时间的定位快照，确保命令不重置位姿或跳过准入。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.PathfindingAssembly;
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
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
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

class PathfindToPoseTest {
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
  private PathfindCommand command;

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
    command = command(rig);
    tick(START, 0);
  }

  private PathfindToPose command(PathfindingRig source) {
    return new PathfindToPose(assembly(source), "map", GOAL);
  }

  private PathfindingAssembly assembly(PathfindingRig source) {
    return new PathfindingAssembly(
        drive, state, () -> Optional.ofNullable(side), () -> now, source.planner);
  }

  @Test
  void gatesReportOnceAcrossAStop() {
    var first = new Point(new Pose2d(15.1, 2.5, Rotation2d.ZERO), true, true, 2, 2, 0, null);
    var pass = new Point(new Pose2d(15.1, 3.2, Rotation2d.ZERO), false, false, 2, 2, 0, null);
    var route = List.of(first, pass, new Point(GOAL, true, true, 2, 2, 0, null));
    var path = new PathfindThroughPoses(assembly(rig), "stops", route, null);
    path.setFeedback(5.5, 4.5);

    var passed = new ArrayList<Integer>();
    path.onGatePassed(passed::add);
    command = path;
    start(START);
    var position = START;
    boolean stoppedAtFirst = false;

    for (int i = 1; i <= 1410 && scheduler.isRunning(command); i++) {
      tick(position, i * .01);
      speed = io.requestedVelocity;
      position =
          position.plus(new Twist2d(speed.vx * .01, speed.vy * .01, speed.omega * .01).exp());

      if (position.getTranslation().getDistance(first.pose().getTranslation()) < .03
          && io.stopped) {
        stoppedAtFirst = true;
      }
    }

    assertTrue(stoppedAtFirst);
    assertEquals(List.of(1, 2, 3), passed);
    assertTrue(position.getTranslation().getDistance(GOAL.getTranslation()) < .03);
    assertStopped();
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

  private void tick(Pose2d pose, double seconds) {
    SimHooks.stepTiming(.01);
    drive.readInputs();
    drive.publishState();
    now = seconds;
    state.accept(
        new Snapshot(pose, speed, Timer.getTimestamp(), true, precise, pose, Quality.VISION));
    rig.planner.readInputs();
    scheduler.run();

    assertSame(pose, state.getPose(), "命令不可重置定位");
  }

  private void start(Pose2d pose) {
    tick(pose, 0);
    scheduler.schedule(command);
    tick(pose, 0);
  }

  private void assertStopped() {
    assertFalse(scheduler.isRunning(command));
    assertTrue(io.stopped);
    assertEquals(0, Math.hypot(io.requestedVelocity.vx, io.requestedVelocity.vy));
    assertEquals(0, io.requestedVelocity.omega);
  }

  @Test
  void practiceAutoRejectsUnsafeStartsAndCancelsOnStationLoss() {
    command.requirePracticeStation();

    try {
      DriverStationSim.setEStop(true);
      enable(false);

      assertFalse(command.preview());

      DriverStationSim.setEStop(false);
      DriverStationSim.setFmsAttached(true);
      enable(true);

      assertTrue(command(rig).preview());
      assertFalse(command.preview());

      start(START);
      assertStopped();

      assertEquals(0, rig.submitted);

      DriverStationSim.setFmsAttached(false);
      enable(true);
      start(START);
      offerPath();
      int before = io.velocityWrites;
      DriverStationSim.setFmsAttached(true);
      enable(true);
      tick(START, .02);

      assertStopped();
      assertEquals(before, io.velocityWrites);

      DriverStationSim.setFmsAttached(false);
      enable(true);
      start(START);
      offerPath();
      before = io.velocityWrites;

      // HAL 发包时会重连。像整车场景一样，在最后一包后断站，由调度器取消。
      DriverStationDataJNI.notifyNewData();
      DriverStationSim.setDsAttached(false);
      DriverStationBackend.refreshData();
      tick(START, .02);
      assertStopped();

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
    start(START);
    assertStopped();

    speed = new ChassisVelocities(.09, .09, 0);
    start(START);
    assertStopped();

    speed = new ChassisVelocities(0, 0, .121);
    start(START);
    assertStopped();

    speed = new ChassisVelocities(.10, 0, .12);

    assertEquals(0, rig.submitted);

    var original = command;
    var blocked = new Pose2d(13.5, 4, Rotation2d.ZERO);
    command = new PathfindToPose(assembly(rig), "blocked", blocked);
    start(START);
    assertStopped();

    command = new PathfindThroughPoses(assembly(rig), "missing", List.of(), null);
    start(START);
    assertStopped();

    var path =
        new PathfindThroughPoses(
            assembly(rig), "feedback", List.of(new Point(GOAL, true, true, 2, 2, 0, null)), null);
    path.setFeedback(5, Double.NaN);
    command = path;
    start(START);
    assertStopped();

    assertEquals(0, rig.submitted);

    command = original;
    start(START);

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
  void missingOrLateInputTimesOutWithoutDirectFallback() {
    start(START);
    tick(START, .999);

    assertTrue(io.stopped);

    offerPath();
    tick(START, 1);
    assertStopped();
    int reads = rig.reads;
    tick(START, 1.2);

    assertEquals(reads, rig.reads);
  }

  @Test
  void cancellationBeatsAResultDeliveredInTheSameCycle() {
    assertTrue(command.preview());

    start(START);
    offerPath();
    rig.planner.readInputs();
    scheduler.cancel(command);
    tick(START, .01);
    assertStopped();

    assertEquals(1, rig.reads);

    start(START);
    tick(START, .02);

    assertTrue(io.stopped);
    assertEquals(2, rig.submitted);

    enable(false);
    tick(START, .03);
    assertStopped();
    enable(true);
    tick(START, .04);

    assertFalse(scheduler.isRunning(command));
    assertEquals(2, rig.submitted);
  }

  @Test
  void checksAllianceAndLocalizationBeforeActingOnAPendingCandidate() {
    start(START);
    offerPath();
    int before = io.velocityWrites;
    side = Alliance.RED;
    tick(START, .02);

    assertEquals(before, io.velocityWrites);

    assertStopped();
    side = Alliance.BLUE;
    start(START);
    offerPath();
    tick(START, .02);

    assertFalse(io.stopped);
    assertEquals(before + 1, io.velocityWrites);

    precise = false;
    tick(START, .03);
    assertStopped();
  }

  @Test
  void invalidMovementOrExcessiveTrackingErrorStopsImmediately() {
    start(START);
    tick(new Pose2d(13.5, 4, Rotation2d.ZERO), .01);
    assertStopped();
    start(START);
    offerPath();
    tick(START, .02);
    tick(new Pose2d(15.1, 1.8, Rotation2d.ZERO), .03);
    assertStopped();
  }

  @Test
  void deadlineCountsWaitingAndFollowingTogether() {
    start(START);
    offerPath();
    tick(START, .85);

    assertFalse(io.stopped);

    tick(START, 14);
    assertStopped();
  }

  @Test
  void pathfindingAlwaysWaitsForASearchEvenCloseToTheGoal() {
    var near = new Pose2d(15.2, 3.61, Rotation2d.ZERO);
    start(near);

    assertEquals(1, rig.submitted);
    assertTrue(io.stopped);

    tick(near, 1.0);
    assertStopped();
  }
}
