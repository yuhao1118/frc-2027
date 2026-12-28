// 用真实 v3 调度器控制等路、取消、跟随与终点停车的先后顺序。
// 只在测试侧喂入带时间的定位快照，确保命令不重置位姿或跳过准入。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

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
    BooleanSupplier canRunPractice = () -> side == Alliance.BLUE && !RobotState.isFMSAttached();
    command =
        new PathfindToPose(
            drive,
            state,
            () -> now,
            rig.planner,
            "map",
            "AUTONOMOUS",
            GOAL,
            canRunPractice,
            () -> false);
    tick(START, 0);
  }

  @Test
  void gatesReportOnceAcrossAStop() {
    var first = new Point(new Pose2d(15.1, 2.5, Rotation2d.ZERO), true, true, 2, 2, 0, null);
    var pass = new Point(new Pose2d(15.1, 3.2, Rotation2d.ZERO), false, false, 2, 2, 0, null);
    var route = List.of(first, pass, new Point(GOAL, true, true, 2, 2, 0, null));
    var path =
        new PathfindThroughPoses(
            drive,
            state,
            () -> now,
            rig.planner,
            "stops",
            "AUTONOMOUS",
            route,
            null,
            () -> side == Alliance.BLUE);

    var passed = new ArrayList<Integer>();
    path.onGatePassed(passed::add);
    start(path);
    var position = START;
    boolean stoppedAtFirst = false;

    int delivered = 0;

    for (int i = 1; i <= 1410 && scheduler.isRunning(path); i++) {
      if (rig.submitted > delivered) {
        rig.offer(rig.start, rig.goal);
        delivered++;
      }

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

  private void tick(Pose2d pose, double seconds) {
    SimHooks.stepTiming(.01);
    drive.readInputs();
    drive.publishState();
    now = seconds;
    state.accept(
        new Snapshot(pose, speed, Timer.getTimestamp(), true, precise, pose, Quality.VISION));
    rig.planner.readPathInputs();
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

      assertFalse(DriveCommands.canNavigate(state, () -> true));

      DriverStationSim.setEStop(false);
      DriverStationSim.setFmsAttached(true);
      enable(true);

      assertTrue(DriveCommands.canNavigate(state, () -> side == Alliance.BLUE));

      start(command);
      assertStopped(command);

      assertEquals(0, rig.submitted);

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
    var blockedPath =
        new PathfindToPose(
            drive,
            state,
            () -> now,
            rig.planner,
            "blocked",
            "AUTONOMOUS",
            blocked,
            () -> true,
            () -> false);
    start(blockedPath);
    assertStopped(blockedPath);

    var emptyPath =
        new PathfindThroughPoses(
            drive,
            state,
            () -> now,
            rig.planner,
            "missing",
            "AUTONOMOUS",
            List.of(),
            null,
            () -> side == Alliance.BLUE);
    start(emptyPath);
    assertStopped(emptyPath);

    var badGate = new Point(blocked, false, false, 2, 2, 0, null);
    var finish = new Point(GOAL, true, true, 2, 2, 0, null);
    var path =
        new PathfindThroughPoses(
            drive,
            state,
            () -> now,
            rig.planner,
            "blocked gate",
            "AUTONOMOUS",
            List.of(badGate, finish),
            null,
            () -> side == Alliance.BLUE);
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
    rig.planner.readPathInputs();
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
  void deadlineCountsWaitingAndFollowingTogether() {
    start(command);
    offerPath();
    tick(START, .85);

    assertFalse(io.stopped);

    tick(START, 14);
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
