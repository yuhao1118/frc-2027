// 用真实 v3 调度器控制等路、取消、跟随与终点停车的先后顺序。
// 只在测试侧喂入带时间的定位快照，确保命令不重置位姿或跳过准入。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.PathfindingAssembly;
import frc.robot.field.FieldAssembly;
import frc.robot.field.NavigationFixture;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.RouteGoal.Point;
import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import frc.robot.pathplanning.planner.PathfindingRig;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DriveStateSnapshot;
import frc.robot.subsystems.drive.DriveStateSnapshot.Quality;
import frc.robot.support.FakeDriveIO;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicInteger;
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
    command = command(rig);
    tick(START, 0);
  }

  private PathfindToPose command(PathfindingRig source) {
    return new PathfindToPose(assembly(source), RouteGoal.toPose("map", GOAL));
  }

  private PathfindingAssembly assembly(PathfindingRig source) {
    return new PathfindingAssembly(
        drive, state, () -> Optional.ofNullable(side), () -> now, source.planner);
  }

  @Test
  void gatesReportOnceAcrossAStopWithoutRereadingGains() {
    var first = new Point(new Pose2d(15.1, 2.5, Rotation2d.ZERO), true, true, 2, 2);
    var pass = new Point(new Pose2d(15.1, 3.2, Rotation2d.ZERO), false, false, 2, 2);
    var route =
        RouteGoal.through(
            "stops",
            FieldAssembly.PRACTICE,
            List.of(first, pass, new Point(GOAL, true, true, 2, 2)));
    var reads = new AtomicInteger();
    command =
        new PathfindToPose(
            assembly(rig),
            route,
            () -> {
              reads.incrementAndGet();
              return Optional.of(new Gains(5.5, 4.5));
            });

    var passed = new ArrayList<Integer>();
    command.onGatePassed(passed::add);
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
    assertEquals(1, reads.get());
    assertEquals(1, rig.planner.requestId());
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
        new DriveStateSnapshot(
            pose, speed, Timer.getTimestamp(), true, precise, pose, Quality.VISION));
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

      assertEquals(0, rig.planner.requestId());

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

    assertEquals(0, rig.planner.requestId());

    var original = command;
    var missing = RouteGoal.through("missing", FieldAssembly.PRACTICE, List.of());
    command = new PathfindToPose(assembly(rig), missing);
    start(START);
    assertStopped();
    command =
        new PathfindToPose(assembly(rig), RouteGoal.toPose("gains", GOAL), Optional::<Gains>empty);
    start(START);
    assertStopped();

    assertEquals(0, rig.planner.requestId());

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
    var reads = new AtomicInteger();
    command =
        new PathfindToPose(
            assembly(rig),
            RouteGoal.toPose("map", GOAL),
            () -> {
              reads.incrementAndGet();
              return Optional.of(new Gains(5, 5));
            });

    assertTrue(command.preview());
    assertEquals(0, reads.get());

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
    assertEquals(2, rig.planner.requestId());

    enable(false);
    tick(START, .03);
    assertStopped();
    enable(true);
    tick(START, .04);

    assertFalse(scheduler.isRunning(command));
    assertEquals(2, rig.planner.requestId());
    assertEquals(2, reads.get());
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

    // 180° 航向差令有限反馈增益溢出。计算失败不能发速度。
    int writes = io.velocityWrites;
    command =
        new PathfindToPose(
            assembly(rig),
            RouteGoal.toPose("overflow", GOAL),
            () -> Optional.of(new Gains(5, Double.MAX_VALUE)));
    start(new Pose2d(GOAL.getTranslation(), Rotation2d.fromDegrees(180)));
    assertStopped();

    assertEquals(writes, io.velocityWrites);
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
  void shortSegmentChecksEveryCellIncludingTheCorner() {
    var blocked = new PathfindingRig(NavigationFixture.blockedApproach());
    assertTrue(blocked.planner.map().ready());

    command = command(blocked);
    start(new Pose2d(14.91, 3.73, Rotation2d.ZERO));
    assertStopped();

    assertEquals(0, blocked.planner.requestId());
    assertEquals(0, blocked.submitted);
  }

  @Test
  void nearbyTargetUsesTheWholeShortSegmentAndStillChecksDrift() {
    var near = new Pose2d(15.2, 3.61, Rotation2d.ZERO);
    start(near);
    tick(near, .12);

    assertTrue(scheduler.isRunning(command));
    assertEquals(0, rig.submitted);

    tick(new Pose2d(14.92, 3.75, Rotation2d.ZERO), .13);
    assertStopped();
    start(new Pose2d(15.2, 3.60, Rotation2d.ZERO));

    assertEquals(0, rig.submitted);

    scheduler.cancel(command);
    start(new Pose2d(15.2, 3.59999, Rotation2d.ZERO));

    assertEquals(1, rig.submitted);

    scheduler.cancel(command);
    assertTrue(io.stopped);
  }

  @Test
  void rotationAndBriefStopsDoNotBypassFinalSettle() {
    var rotated = new Pose2d(GOAL.getTranslation(), Rotation2d.fromDegrees(35));
    start(rotated);
    tick(rotated, .12);

    assertTrue(scheduler.isRunning(command));

    tick(GOAL, .20);
    speed = new ChassisVelocities(.11, 0, 0);
    tick(GOAL, .29);
    speed = new ChassisVelocities();
    tick(GOAL, .30);
    tick(GOAL, .39);

    assertTrue(scheduler.isRunning(command));

    tick(GOAL, .41);
    assertStopped();

    assertEquals(0, rig.submitted);
    assertEquals(1, rig.planner.requestId());
  }

  @Test
  void sameCellCorrectionHasItsOwnTimeout() {
    var near = new Pose2d(15.15, 4.08, Rotation2d.ZERO);
    assertTrue(rig.planner.map().sharesGridCell(near.getTranslation(), GOAL.getTranslation()));

    start(near);
    tick(GOAL, 1.95);
    tick(near, 2.01);
    assertStopped();

    assertEquals(0, rig.submitted);
  }
}
