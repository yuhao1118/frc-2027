// 通过真实调度器推进轨迹、门事件、根图和机构。仅在测试中构造相接的直线。
// 手动喂轮程与电梯位置，控制全程只能重置一次起点。
package frc.robot.opmode.auto;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.Seconds;

import choreo.trajectory.EventMarker;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.commands.drive.FollowTrajectory;
import frc.robot.commands.drive.FollowTrajectory.Reason;
import frc.robot.commands.drive.FollowTrajectory.Result;
import frc.robot.field.FieldTransforms;
import frc.robot.opmode.auto.CourseTuning.Option;
import frc.robot.pathplanning.PathfindingRig;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.superstructure.Superstructure;
import frc.robot.superstructure.Superstructure.Goal;
import frc.robot.superstructure.Superstructure.Status;
import frc.robot.support.FakeDriveIO;
import frc.robot.support.FakeElevatorIO;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.junit.jupiter.api.*;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Coroutine.WaitResult;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

class AutoFactoryTest {
  private final Scheduler scheduler = Scheduler.getDefault();
  private final FakeDriveIO io = new FakeDriveIO();
  private final FakeElevatorIO lift = new FakeElevatorIO();
  private final PoseState pose = new PoseState(Timer::getTimestamp);
  private Drive drive;
  private Elevator elevator;
  private Superstructure root;
  private final PathfindingRig pathfinding = new PathfindingRig();
  private AutoFactory factory;
  private Superstructure.Action action;
  private Alliance side = Alliance.BLUE;
  private int requests;
  private int reads;
  private Command graph;
  private FollowTrajectory first;
  private FollowTrajectory continuation;
  private WaitResult waitResult;
  private boolean completed;

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
    DriverStationBackend.observeUserProgramStarting();
  }

  @BeforeEach
  void start() {
    scheduler.cancelAll();
    SimHooks.pauseTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    drive = new Drive(io, DriveConfig.combatA(), () -> false, Timer::getTimestamp, pose);
    elevator = new Elevator(lift, ElevatorConfig.combatA(), RobotState::isEnabled);
    root = new Superstructure(elevator);
    graph = root.buildRootGraph();
    scheduler.schedule(graph);
    tick(3);
    var standard = TrajectoryConstants.followerTuning();
    factory =
        new AutoFactory(
            drive,
            pose,
            this::alliance,
            Timer::getTimestamp,
            pathfinding.planner,
            Map.of(
                "first", new AutoFactory.Route(Optional.of(line(1)), standard, false),
                "next", new AutoFactory.Route(Optional.of(line(1.4)), standard, false),
                "missing", new AutoFactory.Route(Optional.empty(), standard, false),
                "empty",
                    new AutoFactory.Route(
                        Optional.of(
                            new Trajectory<SwerveSample>("empty", List.of(), List.of(), List.of())),
                        standard,
                        false)));
  }

  @Test
  void switchingPreviewsDoesNotSearchOrResetAndStartUsesLatestPose() {
    var dynamic = factory.pathfind();
    var preview = new Pose2d(5, 4, Rotation2d.ZERO);
    drive.resetPose(preview);
    factory.preview("first");
    dynamic.preview();
    dynamic.clearPreview();
    factory.preview("next");
    dynamic.preview();
    assertEquals(0, pathfinding.planner.requestId());
    assertEquals(preview, pose.getPose());
    var actual = new Pose2d(5.35, 4.35, Rotation2d.fromDegrees(10));
    drive.resetPose(actual);
    scheduler.schedule(dynamic);
    tick(1);
    assertEquals(1, pathfinding.submitted);
    assertEquals(actual.getTranslation(), pathfinding.start);
    assertEquals(actual, pose.getPose());
    assertTrue(io.stopped);
    scheduler.cancel(dynamic);
    assertTrue(io.stopped);
    assertTrue(scheduler.isRunning(graph));
  }

  @Test
  void tuningRequiresPracticeDriverStationAndBlueAlliance() {
    var blue = Optional.of(Alliance.BLUE);
    assertTrue(AutoFactory.tuningStationReady(blue));
    assertFalse(AutoFactory.tuningStationReady(Optional.empty()));
    assertFalse(AutoFactory.tuningStationReady(Optional.of(Alliance.RED)));
    try {
      DriverStationSim.setFmsAttached(true);
      DriverStationSim.notifyNewData();
      assertFalse(AutoFactory.tuningStationReady(blue));
      DriverStationSim.setFmsAttached(false);
      // notifyNewData 会把模拟驾驶站重新连上。这里只刷新框架缓存。
      DriverStationSim.setDsAttached(false);
      DriverStationBackend.refreshData();
      assertFalse(AutoFactory.tuningStationReady(blue));
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEStop(true);
      DriverStationSim.notifyNewData();
      assertFalse(AutoFactory.tuningStationReady(blue));
    } finally {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEStop(false);
      DriverStationSim.notifyNewData();
    }
  }

  @Test
  void attachingFmsDuringATrialCancelsAndStopsTheDrive() {
    var trial = new CourseTuning();
    var inputs = new CourseTuningInputs();
    inputs.mode = "SIM";
    inputs.team = 6766;
    inputs.boot = "a".repeat(32);
    inputs.registered = true;
    var limits = TrajectoryConstants.followerTuning();
    var option = Option.SPRINT;
    trial.update(inputs, 0, option, limits, true, true, true);
    trial.update(inputs, .2, option, limits, true, true, true);
    var packet = "v1|" + inputs.boot + "|1|" + "b".repeat(32) + "|course-sprint|kpXy|1|";
    inputs.capture(packet + "1|0", 1);
    trial.update(inputs, .3, option, limits, true, true, true);
    inputs.capture(packet + "2|1", 2);
    trial.update(inputs, .4, option, limits, true, true, true);
    trial.update(
        inputs, .5, option, limits, false, AutoFactory.tuningStationReady(alliance()), true);
    var command =
        new FollowTrajectory(
                drive,
                pose,
                option.route,
                () -> Optional.of(line(1)),
                this::alliance,
                true,
                Timer::getTimestamp)
            .forTrial(trial);
    scheduler.schedule(command);
    tick(2);
    assertEquals(Result.RUNNING, command.result());
    try {
      DriverStationSim.setFmsAttached(true);
      DriverStationSim.notifyNewData();
      trial.update(
          inputs, .52, option, limits, false, AutoFactory.tuningStationReady(alliance()), false);
      tick(1);
      assertEquals(Result.CANCELLED, command.result());
      assertEquals(Reason.CANCELLED, command.reason());
      assertTrue(io.stopped);
    } finally {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.notifyNewData();
    }
  }

  @AfterEach
  void stop() {
    scheduler.cancelAll();
    drive.close();
    elevator.close();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    SimHooks.resumeTiming();
  }

  // 与跟随器测试相同的五次时间律，速度与位置匹配，供 Choreo 插值。
  private static Trajectory<SwerveSample> line(double x) {
    var samples = new ArrayList<SwerveSample>();
    for (int i = 0; i <= 40; i++) {
      double z = i / 40.0;
      double u = z * z * z * (10 - 15 * z + 6 * z * z);
      double speed = 30 * z * z * (1 - z) * (1 - z);
      samples.add(
          new SwerveSample(
              i * .01, x + .4 * u, 2, 0, speed, 0, 0, 0, 0, 0, new double[4], new double[4]));
    }
    return new Trajectory<>("line", samples, List.of(0), List.of(new EventMarker(.2, "pass")));
  }

  private void tick(int count) {
    for (int i = 0; i < count; i++) {
      SimHooks.stepTiming(.01);
      drive.readInputs();
      drive.publishState();
      drive.stopIfUnhealthy();
      elevator.readInputs();
      scheduler.run();
      root.publishStatus();
    }
  }

  private Optional<Alliance> alliance() {
    reads++;
    return Optional.of(side);
  }

  // 赛季路线示例。外层不占用机构，底盘依次交给跟随、停车等待和续段。
  private Command twoLines(int gate, String next) {
    return Command.noRequirements(coroutine -> runTwoLines(coroutine, gate, next))
        .whenExited(
            () -> {
              if (action != null && !action.isFinished()) {
                action.withdraw();
              }
            })
        .named("TwoLines");
  }

  private void runTwoLines(Coroutine coroutine, int gate, String next) {
    action = null;
    waitResult = null;
    completed = false;
    continuation = null;
    first = null;
    var rejected = factory.rejectUnknown("first", next);
    if (rejected.isPresent()) {
      coroutine.await(rejected.get());
      return;
    }

    var frozen = alliance();
    first =
        factory
            .first("first", frozen)
            .onGate(
                gate,
                () -> {
                  requests++;
                  action = root.request(Goal.UPPER);
                })
            .abortWhen(() -> action != null && action.isFinished() && !action.ready());
    if (!coroutine.await(first).successful()
        || first.result() != Result.SUCCESS
        || action == null) {
      return;
    }

    // 等待命令被抢占时不会写入 waitResult，调度成功本身不足以证明等待完成。
    if (!action.isFinished()
        && (!coroutine.await(waitForLift()).successful()
            || waitResult != WaitResult.CONDITION_MET)) {
      return;
    }
    if (!pose.healthy() || !action.ready()) {
      return;
    }

    continuation = factory.next(next, frozen, first.endPose());
    completed =
        coroutine.await(continuation).successful() && continuation.result() == Result.SUCCESS;
  }

  private Command waitForLift() {
    return drive
        .run(
            waiter -> {
              drive.stop();
              waitResult =
                  waiter.waitUntil(() -> action.isFinished() || !pose.healthy(), Seconds.of(1));
            })
        .whenExited(drive::stop)
        .named("WaitForLift");
  }

  private Command begin(int gate, String next) {
    var command = twoLines(gate, next);
    scheduler.schedule(command);
    tick(30);
    assertEquals(0, requests);
    io.distanceMeters = .2;
    tick(5);
    io.distanceMeters = .4;
    tick(40);
    return command;
  }

  private void assertDidNotContinue(Command command) {
    assertFalse(scheduler.isScheduledOrRunning(command));
    assertFalse(completed);
    assertNull(continuation);
  }

  @Test
  void passFiresOnceAndWaitsForThisAction() {
    var command = begin(1, "next");
    assertEquals(1, requests);
    assertTrue(io.stopped);
    assertTrue(scheduler.isRunning(command));
    assertEquals(Result.SUCCESS, first.result());
    assertNull(continuation);
    assertEquals("WaitForLift", scheduler.getRunningCommandsFor(drive).getFirst().name());
    lift.positionMeters = lift.targetMeters;
    tick(30);
    io.distanceMeters = .6;
    tick(20);
    io.distanceMeters = .8;
    tick(50);
    assertTrue(completed);
    assertFalse(scheduler.isScheduledOrRunning(command));
    assertEquals(Result.SUCCESS, continuation.result());
    assertTrue(action.ready());
    assertTrue(io.stopped);
    assertEquals(1.8, pose.getPose().getX(), .001);
    assertEquals(1, requests);
    assertEquals(1, reads);
  }

  @Test
  void redUsesFinalSettleAndFreezesAlliance() {
    side = Alliance.RED;
    var command = begin(2, "next");
    assertEquals(1, requests);
    side = Alliance.BLUE;
    tick(4);
    lift.positionMeters = lift.targetMeters;
    tick(30);
    io.distanceMeters = .6;
    tick(20);
    io.distanceMeters = .8;
    tick(50);
    assertTrue(completed);
    assertFalse(scheduler.isScheduledOrRunning(command));
    assertEquals(Result.SUCCESS, continuation.result());
    assertEquals(
        FieldTransforms.forAlliance(line(1.4), true).getFinalPose(false).orElseThrow().getX(),
        pose.getPose().getX(),
        .001);
    assertEquals(1, reads);
  }

  @Test
  void rejectsGapWithoutResettingAgain() {
    var command = begin(1, "first");
    lift.positionMeters = lift.targetMeters;
    tick(40);
    assertFalse(scheduler.isScheduledOrRunning(command));
    assertFalse(completed);
    assertEquals(Reason.DISCONTINUITY, continuation.reason());
    assertEquals(1.4, pose.getPose().getX(), .001);
    assertTrue(io.stopped);
  }

  @Test
  void driftDuringWaitRejectsContinuation() {
    var command = begin(1, "next");
    io.distanceMeters = .5;
    lift.positionMeters = lift.targetMeters;
    tick(40);
    assertFalse(scheduler.isScheduledOrRunning(command));
    assertFalse(completed);
    assertEquals(Reason.DISCONTINUITY, continuation.reason());
    assertEquals(1.5, pose.getPose().getX(), .001);
  }

  @Test
  void failureAndTimeoutDoNotResume() {
    var command = begin(1, "next");
    tick(110);
    assertDidNotContinue(command);
    assertEquals(WaitResult.TIMED_OUT, waitResult);
    assertEquals(Status.CANCELLED, action.status());
    assertTrue(io.stopped);
  }

  @Test
  void rejectedAtGateDoesNotWaitOrRetry() {
    lift.initialized = false;
    var command = begin(1, "next");
    lift.initialized = true;
    tick(50);
    assertDidNotContinue(command);
    assertEquals(Reason.REQUEST_FAILED, first.reason());
    assertEquals("RESETTING", action.blockedBy());
    assertEquals(1, requests);
    assertTrue(io.stopped);
  }

  @Test
  void cancellingRootFailsHandoff() {
    var command = begin(1, "next");
    scheduler.cancel(graph);
    tick(5);
    assertDidNotContinue(command);
    assertEquals(Status.CANCELLED, action.status());
    assertTrue(io.stopped);
  }

  @Test
  void interruptionDoesNotWithdrawAnotherRequest() {
    var command = begin(1, "next");
    var replacement = root.request(Goal.LOWER);
    scheduler.cancel(command);
    tick(5);
    assertDidNotContinue(command);
    assertEquals(Status.RUNNING, replacement.status());
    assertTrue(io.stopped);
  }

  @Test
  void losingDriveReleasesOnlyOurAction() {
    var command = begin(1, "next");
    var lock = drive.lockWheels();
    scheduler.schedule(lock);
    tick(6);
    assertDidNotContinue(command);
    assertNull(waitResult);
    assertEquals(List.of(lock), scheduler.getRunningCommandsFor(drive));
    assertEquals(Status.CANCELLED, action.status());
    assertTrue(io.locked);
  }

  @Test
  void replacementOnTheMoveStopsBeforeTheNextGate() {
    var command = twoLines(1, "next");
    scheduler.schedule(command);
    tick(30);
    io.distanceMeters = .2;
    tick(5);
    assertEquals(Status.RUNNING, action.status());
    assertEquals(Result.RUNNING, first.result());
    var replacement = root.request(Goal.LOWER);
    tick(5);
    assertDidNotContinue(command);
    assertEquals(Reason.REQUEST_FAILED, first.reason());
    assertEquals(Status.SUPERSEDED, action.status());
    assertEquals(Status.RUNNING, replacement.status());
    assertEquals(1, requests);
    assertTrue(io.stopped);
  }

  @Test
  void invalidOrDuplicateGateCannotReplaceTheFirstCallback() {
    var path = factory.first("first", alliance());
    assertThrows(IllegalArgumentException.class, () -> path.onGate(0, () -> fail()));
    path.onGate(1, () -> requests++);
    assertThrows(IllegalArgumentException.class, () -> path.onGate(1, () -> fail()));
    scheduler.schedule(path);
    tick(30);
    io.distanceMeters = .2;
    tick(5);
    assertEquals(1, requests);
  }

  @Test
  void stationaryRobotTimesOutAndRescheduleStartsFresh() {
    var path = (FollowTrajectory) factory.command("first");
    scheduler.schedule(path);
    tick(270);
    assertEquals(Reason.GATE_TIMEOUT, path.reason());
    assertTrue(io.stopped);
    scheduler.schedule(path);
    tick(2);
    assertEquals(Result.RUNNING, path.result());
    assertEquals(Reason.NONE, path.reason());
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    tick(2);
    assertEquals(Result.CANCELLED, path.result());
    assertTrue(io.stopped);
  }

  @Test
  void invalidStartsDoNotMoveOrReset() {
    var missing = (FollowTrajectory) factory.command("missing");
    scheduler.schedule(missing);
    tick(2);
    assertEquals(Reason.MISSING_TRAJECTORY, missing.reason());
    var empty = (FollowTrajectory) factory.command("empty");
    scheduler.schedule(empty);
    tick(2);
    assertEquals(Reason.EMPTY_TRAJECTORY, empty.reason());
    scheduler.schedule(factory.command("Hold"));
    tick(2);
    assertTrue(io.locked);
    scheduler.schedule(factory.command("typo"));
    tick(2);
    assertTrue(io.stopped);
    io.connected = false;
    tick(15);
    var unhealthy = (FollowTrajectory) factory.command("first");
    scheduler.schedule(unhealthy);
    tick(2);
    assertEquals(Reason.POSE_UNHEALTHY, unhealthy.reason());
    assertEquals(0, pose.getPose().getX(), .001);
  }

  @Test
  void missingGateIsExplicitAndNewRunHasNoStaleResult() {
    var command = begin(3, "next");
    assertDidNotContinue(command);
    assertEquals(Result.SUCCESS, first.result());
    assertNull(action);
    assertEquals(0, requests);
    scheduler.schedule(command);
    tick(2);
    assertTrue(scheduler.isRunning(command));
    assertEquals(Result.RUNNING, first.result());
    assertEquals(Reason.NONE, first.reason());
  }

  @Test
  void switchingModeDoesNotLeaveAWaitingRequest() {
    var command = begin(1, "next");
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.notifyNewData();
    tick(4);
    assertDidNotContinue(command);
    assertEquals(Status.CANCELLED, action.status());
    assertTrue(io.stopped);
  }

  @Test
  void stalePoseDuringHandoffStopsAndWithdraws() {
    var command = begin(1, "next");
    io.timestampOffset = -.4;
    tick(20);
    assertDidNotContinue(command);
    assertFalse(pose.healthy());
    assertEquals(Status.CANCELLED, action.status());
    assertTrue(io.stopped);
  }

  @Test
  void invalidContinuationStopsBeforeFirstReset() {
    for (String name : List.of("Hold", "typo")) {
      var command = twoLines(1, name);
      scheduler.schedule(command);
      tick(4);
      assertDidNotContinue(command);
      assertEquals(0, pose.getPose().getX(), .001);
      assertTrue(io.stopped);
      assertFalse(io.locked);
    }
  }

  @Test
  void unknownSegmentHasItsOwnReason() {
    var path = factory.first("typo", alliance());
    scheduler.schedule(path);
    tick(2);
    assertEquals(Reason.UNKNOWN_ROUTE, path.reason());
    assertEquals(Result.FAULT, path.result());
    assertEquals(0, pose.getPose().getX(), .001);
    assertTrue(io.stopped);
  }

  @Test
  void separateGateCallbacksRunOncePerPassAndRestart() {
    var passed = new ArrayList<Integer>();
    var path =
        factory
            .first("first", alliance())
            .onGate(1, () -> passed.add(1))
            .onGate(2, () -> passed.add(2));
    for (int run = 0; run < 2; run++) {
      passed.clear();
      scheduler.schedule(path);
      tick(30);
      assertTrue(passed.isEmpty());
      io.distanceMeters += .2;
      tick(25);
      assertEquals(List.of(1), passed);
      io.distanceMeters += .2;
      tick(40);
      assertEquals(List.of(1, 2), passed);
      assertEquals(Result.SUCCESS, path.result());
    }
  }

  @Test
  void gateTimeoutAfterRequestDoesNotContinueEvenWithReadyLift() {
    var command = twoLines(1, "next");
    scheduler.schedule(command);
    tick(30);
    io.distanceMeters = .2;
    tick(5);
    lift.positionMeters = lift.targetMeters;
    tick(270);
    assertTrue(action.ready());
    assertEquals(Reason.GATE_TIMEOUT, first.reason());
    assertDidNotContinue(command);
    assertTrue(io.stopped);
  }
}
