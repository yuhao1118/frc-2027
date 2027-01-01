// 验证到点与朝向辅助的稳定到位、超时、接管及结束行为。
// 用 FakeDriveIO 做纯命令逻辑测试，命令由 v3 调度器驱动；native 集成另测。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import frc.robot.Constants;
import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.field.FieldDefinition;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.pathplanning.PathPlannerBridge;
import frc.robot.robotstate.ObstacleState;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.FakeDriveIO;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class DriveAssistTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
    TunableRegistry.registerBackend("/Pathfinding", new MockTunableBackend());

    // 占用机构的命令只能在机器人启动时调度；显式通知框架初始化结束。
    RobotState.observeUserProgramStarting();
  }

  @BeforeEach
  void setUp() {
    SimHooks.pauseTiming();
    Scheduler.getDefault().cancelAll();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void tearDown() {
    Scheduler.getDefault().cancelAll();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    SimHooks.resumeTiming();
  }

  // 一个控制周期：推进仿真时间、读输入并发布状态，再让调度器执行命令。
  private static void tick(Drive drive) {
    SimHooks.stepTiming(Constants.LOOP_PERIOD_SECONDS);
    drive.readInputs();
    drive.publishState();
    drive.stopIfUnhealthy();
    Scheduler.getDefault().run();
  }

  // 每个用例独立的底盘；这些用例只经 resetPose 提供位姿，不送入视觉观测。
  private static Drive drive(FakeDriveIO io, PoseState poseState) {
    return new Drive(io, DriveConfig.combatA(), () -> false, Timer::getTimestamp, poseState);
  }

  private static PathPlannerBridge alignment(Drive drive, PoseState state) {
    return new PathPlannerBridge(
        drive,
        state,
        new ObstacleState(),
        FieldDefinition.PRACTICE.loadField(),
        FieldNavigationGrid.unavailable("no map"),
        Timer::getTimestamp);
  }

  private static void scheduleAndTick(Drive drive, Command command) {
    Scheduler.getDefault().schedule(command);
    tick(drive);
  }

  // 推进到命令结束或达到最大周期数。
  private static void runUntilFinished(Drive drive, Command command, int maxCycles) {
    for (int i = 0; i < maxCycles && Scheduler.getDefault().isRunning(command); i++) {
      tick(drive);
    }
  }

  @Test
  void directCommandsLimitCombinedSpeedAndPreserveDriverSlowMode() {
    var io = new FakeDriveIO();
    var state = new PoseState(Timer::getTimestamp);
    var target = new Pose2d(3, 0, Rotation2d.ZERO);
    try (var drive = drive(io, state);
        var paths = alignment(drive, state)) {
      tick(drive);
      drive.resetPose(Pose2d.ZERO);
      var direct = new DirectDriveToPose(paths, Timer::getTimestamp).withGoalPose(target);
      var line = new DirectDriveAlongLine(drive, state, target, Timer::getTimestamp);
      for (double bad : new double[] {0, -1, Double.NaN, Double.POSITIVE_INFINITY}) {
        assertThrows(IllegalArgumentException.class, () -> direct.withApproachMeters(bad));
        assertThrows(IllegalArgumentException.class, () -> line.withSpeedLimit(bad));
      }

      scheduleAndTick(drive, direct.withPathConstraints(paths.constraintsForSpeed(.6)));
      runUntilFinished(drive, direct, 35);
      assertEquals(.6, io.requestedVelocity.vx, .01);
      assertThrows(
          IllegalStateException.class,
          () -> direct.withPathConstraints(paths.constraintsForSpeed(1)));
      Scheduler.getDefault().cancel(direct);

      var slow = new DriveRequest(true, 1, 0, 0, true, Rotation2d.ZERO);
      scheduleAndTick(drive, line.withSpeedLimit(.8).withDriverInput(() -> slow));
      runUntilFinished(drive, line, 35);
      assertEquals(.8 * slow.speedScale(), io.requestedVelocity.vx, .01);
      assertThrows(IllegalStateException.class, () -> line.withSpeedLimit(1));
      Scheduler.getDefault().cancel(line);

      var normal = new DirectDriveToPose(paths, Timer::getTimestamp).withGoalPose(target);
      scheduleAndTick(drive, normal);
      runUntilFinished(drive, normal, 85);
      assertEquals(2, io.requestedVelocity.vx, .01);
      Scheduler.getDefault().cancel(normal);
    }
  }

  @Test
  void holdRemainsActiveUntilManualOverride() {
    var io = new FakeDriveIO();
    var override = new AtomicReference<>(false);
    var poseState = new PoseState(Timer::getTimestamp);

    try (var drive = drive(io, poseState);
        var paths = alignment(drive, poseState)) {
      tick(drive);
      drive.resetPose(Pose2d.ZERO);
      var c =
          new DirectDriveToPose(paths, Timer::getTimestamp)
              .withGoalPose(Pose2d.ZERO)
              .withManualOverride(override::get);

      scheduleAndTick(drive, c);
      runUntilFinished(drive, c, 530);

      assertTrue(c.atGoal());
      assertTrue(Scheduler.getDefault().isRunning(c));

      override.set(true);
      tick(drive);

      assertFalse(Scheduler.getDefault().isRunning(c));
      assertFalse(c.atGoal());
      assertTrue(io.stopped);
    }
  }

  @Test
  void headingVelocityLimitsBothDirectionsAndBrakesFromPreviousCommand() {
    double dt = Constants.LOOP_PERIOD_SECONDS;
    double step = 10 * dt;
    double max = 4;

    assertEquals(step, DriveWithHeading.headingVelocity(0, Math.PI, max, dt), 1e-12);
    assertEquals(-step, DriveWithHeading.headingVelocity(0, -Math.PI, max, dt), 1e-12);
    assertEquals(1.0 - step, DriveWithHeading.headingVelocity(1.0, 0, max, dt), 1e-12);
    assertEquals(0, DriveWithHeading.headingVelocity(step / 2, 0, max, dt), 1e-12);
    assertEquals(max, DriveWithHeading.headingVelocity(max, Math.PI, max, dt), 1e-12);
    assertEquals(-max, DriveWithHeading.headingVelocity(-max, -Math.PI, max, dt), 1e-12);
  }

  @Test
  void headingWrapsAndDriverTurningEndsAssist() {
    // 179° 与 -179° 只差 2°，验证航向缠绕；驾驶员转向即释放。
    var io = new FakeDriveIO();
    var request = new AtomicReference<>(new DriveRequest(true, .3, 0, 0, false, Rotation2d.ZERO));
    var poseState = new PoseState(Timer::getTimestamp);

    try (var drive = drive(io, poseState)) {
      tick(drive);
      drive.resetPose(new Pose2d(0, 0, Rotation2d.fromDegrees(179)));
      var command = new DriveWithHeading(drive, poseState, request::get);
      scheduleAndTick(drive, command);
      drive.resetPose(new Pose2d(0, 0, Rotation2d.fromDegrees(-179)));
      runUntilFinished(drive, command, 20);

      assertTrue(Scheduler.getDefault().isRunning(command));
      assertEquals(Math.toRadians(-2) * 5, io.requestedVelocity.omega, .02);

      request.set(new DriveRequest(true, .3, 0, .3, false, Rotation2d.ZERO));
      tick(drive);

      assertFalse(Scheduler.getDefault().isRunning(command));
    }
  }

  @Tag("drive")
  @Test
  void approachAdvancesOnceBeforeFinalStability() {
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);

    try (var drive = drive(io, pose);
        var paths = alignment(drive, pose)) {
      tick(drive);
      drive.resetPose(new Pose2d(1, 3, Rotation2d.ZERO));
      var goal = new Pose2d(3, 3, Rotation2d.ZERO);
      var align =
          new DirectDriveToPose(paths, Timer::getTimestamp)
              .withGoalPose(goal)
              .withApproachMeters(.6);

      scheduleAndTick(drive, align);
      // 离接近点只有 5 cm 时应切到最终目标。随后退到接近点前方，仍应朝终点加速。
      drive.resetPose(new Pose2d(2.35, 3, Rotation2d.ZERO));
      runUntilFinished(drive, align, 20);

      assertTrue(io.requestedVelocity.vx > .3);
      assertFalse(align.atGoal());

      drive.resetPose(new Pose2d(2.6, 3, Rotation2d.ZERO));
      runUntilFinished(drive, align, 30);
      assertTrue(io.requestedVelocity.vx > 0);

      drive.resetPose(goal);
      runUntilFinished(drive, align, 20);

      assertTrue(align.atGoal());

      drive.resetPose(new Pose2d(2, 3, Rotation2d.ZERO));
      tick(drive);

      assertFalse(align.atGoal());
    }
  }

  @Test
  void invalidApproachAndTotalTimeoutStopDrive() {
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);

    try (var drive = drive(io, pose);
        var paths = alignment(drive, pose)) {
      tick(drive);
      drive.resetPose(Pose2d.ZERO);
      var invalid =
          new DirectDriveToPose(paths, Timer::getTimestamp)
              .withGoalPose(new Pose2d(-8, 2, Rotation2d.ZERO))
              .withApproachMeters(.6);

      drive.resetPose(new Pose2d(-8.8, 2, Rotation2d.ZERO));
      scheduleAndTick(drive, invalid);

      assertFalse(Scheduler.getDefault().isRunning(invalid));
      assertTrue(io.stopped);

      drive.resetPose(new Pose2d(1, 3, Rotation2d.ZERO));
      var far =
          new DirectDriveToPose(paths, Timer::getTimestamp)
              .withGoalPose(new Pose2d(3, 3, Rotation2d.ZERO))
              .withApproachMeters(.6);
      scheduleAndTick(drive, far);
      runUntilFinished(drive, far, 480);
      drive.resetPose(new Pose2d(2.4, 3, Rotation2d.ZERO));
      runUntilFinished(drive, far, 30);

      assertFalse(Scheduler.getDefault().isRunning(far));
      assertTrue(io.stopped);
    }
  }

  @Test
  void bothAssistsStopBeforeSendingVelocityOnTimeout() {
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);

    try (var drive = drive(io, pose);
        var paths = alignment(drive, pose)) {
      tick(drive);
      drive.resetPose(Pose2d.ZERO);
      var goal = new Pose2d(1, 1, Rotation2d.ZERO);
      var now = new AtomicReference<>(0.);
      var direct = new DirectDriveToPose(paths, now::get).withGoalPose(goal);

      scheduleAndTick(drive, direct);
      int before = io.velocityWrites;
      now.set(5.);
      tick(drive);

      assertFalse(Scheduler.getDefault().isRunning(direct));
      assertEquals(before, io.velocityWrites);
      assertTrue(io.stopped);

      var reads = new AtomicInteger();
      var assist =
          new DirectDriveAlongLine(drive, pose, goal, now::get)
              .withDriverInput(
                  () -> {
                    reads.incrementAndGet();
                    return new DriveRequest(true, .5, 0, 0, false, Rotation2d.ZERO);
                  });

      scheduleAndTick(drive, assist);
      before = io.velocityWrites;
      int previousReads = reads.get();
      now.set(10.);
      tick(drive);

      assertFalse(Scheduler.getDefault().isRunning(assist));
      assertEquals(previousReads + 1, reads.get());
      assertEquals(before, io.velocityWrites);
      assertTrue(io.stopped);
    }
  }

  @Test
  void lineNeedsDriverInputAndResamplesItWhenScheduledAgain() {
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);
    var scheduler = Scheduler.getDefault();

    try (var drive = drive(io, pose)) {
      tick(drive);
      drive.resetPose(Pose2d.ZERO);
      var missing = new DirectDriveAlongLine(drive, pose, Pose2d.ZERO, Timer::getTimestamp);
      int before = io.velocityWrites;
      scheduleAndTick(drive, missing);

      assertFalse(scheduler.isRunning(missing));
      assertTrue(io.stopped);
      assertEquals(before, io.velocityWrites);

      var input = new AtomicReference<>(new DriveRequest(true, .5, 0, 0, false, Rotation2d.ZERO));
      var line =
          new DirectDriveAlongLine(drive, pose, Pose2d.ZERO, Timer::getTimestamp)
              .withDriverInput(input::get);
      assertEquals("DirectDriveAlongLine", line.name());
      assertEquals(Set.of(drive), line.requirements());
      scheduleAndTick(drive, line);
      assertTrue(io.requestedVelocity.vx > 0);
      scheduler.cancel(line);
      assertTrue(io.stopped);
      assertThrows(IllegalStateException.class, () -> line.withDriverInput(input::get));

      input.set(new DriveRequest(true, -.5, 0, 0, false, Rotation2d.ZERO));
      scheduleAndTick(drive, line);
      assertTrue(io.requestedVelocity.vx < 0);
    }
  }

  @Test
  void firstStablePoseWinsAtDeadlineAndLaterDriftDoesNotTimeOut() {
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);
    var now = new AtomicReference<>(0.);

    try (var drive = drive(io, pose);
        var paths = alignment(drive, pose)) {
      tick(drive);
      var goal = new Pose2d(3, 3, Rotation2d.ZERO);
      drive.resetPose(Pose2d.ZERO);
      var command = new DirectDriveToPose(paths, now::get).withGoalPose(goal);
      scheduleAndTick(drive, command);
      drive.resetPose(goal);
      now.set(4.85);
      tick(drive);
      now.set(4.999);
      tick(drive);
      assertFalse(command.atGoal());
      now.set(5.);
      tick(drive);
      assertTrue(command.atGoal());

      drive.resetPose(new Pose2d(2, 3, Rotation2d.ZERO));
      now.set(11.);
      tick(drive);
      assertTrue(Scheduler.getDefault().isRunning(command));
      assertFalse(command.atGoal());
      assertTrue(io.requestedVelocity.vx > 0);
    }
  }

  @Tag("drive")
  @Test
  void lateralOverrideUsesRawIntentInTheCorrectFrame() {
    var x = Rotation2d.ZERO;
    var y = Rotation2d.CCW_90DEG;

    for (var reference : List.of(x, Rotation2d.PI)) {
      var forward = new DriveRequest(true, 1, 0, 0, false, reference);

      assertFalse(forward.lateralOverride(x));
      assertTrue(forward.lateralOverride(y));

      var edge = new DriveRequest(true, 0, .25, .15, false, reference);
      assertFalse(edge.lateralOverride(x));

      var slow = new DriveRequest(true, 0, .251, 0, true, reference);
      assertTrue(slow.lateralOverride(x));
    }
  }

  @Tag("drive")
  @Test
  void lateralAllowsTravelAndRestartsTimeoutOnlyWhenLineIsLost() {
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);

    try (var drive = drive(io, pose)) {
      tick(drive);
      drive.resetPose(new Pose2d(1, 3, Rotation2d.ZERO));
      io.measuredVelocity = new ChassisVelocities(1, 0, 0);
      var request = new AtomicReference<>(new DriveRequest(true, 1, 0, 0, false, Rotation2d.ZERO));
      var align =
          new DirectDriveAlongLine(
                  drive, pose, new Pose2d(3, 3, Rotation2d.ZERO), Timer::getTimestamp)
              .withDriverInput(request::get);

      scheduleAndTick(drive, align);
      runUntilFinished(drive, align, 530);

      assertTrue(Scheduler.getDefault().isRunning(align));
      assertEquals(2, io.requestedVelocity.vx, .03);

      request.set(new DriveRequest(true, -1, 0, 0, true, Rotation2d.ZERO));
      runUntilFinished(drive, align, 130);

      assertEquals(-.5, io.requestedVelocity.vx, .03);

      io.measuredVelocity = new ChassisVelocities();
      drive.resetPose(new Pose2d(1, 2, Rotation2d.ZERO));
      request.set(new DriveRequest(true, 0, 0, 0, true, Rotation2d.ZERO));
      runUntilFinished(drive, align, 90);

      assertTrue(Scheduler.getDefault().isRunning(align));
      assertEquals(0, io.requestedVelocity.vx, .02);
      assertEquals(.25, io.requestedVelocity.vy, .03);

      runUntilFinished(drive, align, 430);

      assertFalse(Scheduler.getDefault().isRunning(align));
      assertTrue(io.stopped);
    }
  }

  @Test
  void approachOnlyAppliesToFixedGoalsAndHoldingUsesMeasuredTolerance() {
    var io = new FakeDriveIO();
    var state = new PoseState(Timer::getTimestamp);
    try (var drive = drive(io, state);
        var paths = alignment(drive, state)) {
      tick(drive);
      drive.resetPose(Pose2d.ZERO);
      var fixed = new DirectDriveToPose(paths, Timer::getTimestamp).withApproachMeters(.4);
      assertThrows(IllegalStateException.class, () -> fixed.withGoalPose(Optional::empty));
      var track =
          new DirectDriveToPose(paths, Timer::getTimestamp)
              .withGoalPose(() -> Optional.of(Pose2d.ZERO))
              .withEndTolerance(new EndTolerance(.005, Math.toRadians(1)))
              .withStopTolerance(new EndTolerance(.02, Math.toRadians(2)));
      assertThrows(IllegalStateException.class, () -> track.withApproachMeters(.4));
      drive.resetPose(new Pose2d(.03, 0, Rotation2d.ZERO));
      scheduleAndTick(drive, track);
      runUntilFinished(drive, track, 21);
      assertFalse(track.atGoal());
      drive.resetPose(Pose2d.ZERO);
      runUntilFinished(drive, track, 21);
      assertTrue(track.atGoal());
      assertTrue(Scheduler.getDefault().isRunning(track));
      assertThrows(IllegalStateException.class, () -> track.withGoalPose(Pose2d.ZERO));
    }
  }

  @Test
  void smallGoalChangesOutsideStopToleranceRestartTracking() {
    var io = new FakeDriveIO();
    var state = new PoseState(Timer::getTimestamp);
    try (var drive = drive(io, state);
        var paths = alignment(drive, state)) {
      tick(drive);
      drive.resetPose(Pose2d.ZERO);
      var goal = new AtomicReference<>(Pose2d.ZERO);
      var track =
          new DirectDriveToPose(paths, Timer::getTimestamp)
              .withGoalPose(() -> Optional.of(goal.get()))
              .withStopTolerance(new EndTolerance(.01, Math.toRadians(.2)));
      scheduleAndTick(drive, track);
      runUntilFinished(drive, track, 20);
      assertTrue(track.atGoal());
      goal.set(new Pose2d(.015, 0, Rotation2d.ZERO));
      tick(drive);
      assertFalse(track.atGoal());
      assertTrue(io.requestedVelocity.vx > 0);
      drive.resetPose(goal.get());
      runUntilFinished(drive, track, 20);
      assertTrue(track.atGoal());
      goal.set(new Pose2d(.015, 0, Rotation2d.fromDegrees(.3)));
      tick(drive);
      assertFalse(track.atGoal());
      assertTrue(io.requestedVelocity.omega > 0);
      drive.resetPose(goal.get());
      runUntilFinished(drive, track, 20);
      assertTrue(track.atGoal());
      assertTrue(Scheduler.getDefault().isRunning(track));
    }
  }

  @Test
  void trackingHoldsUntilCanceledAndStopsOnLoss() {
    var io = new FakeDriveIO();
    var state = new PoseState(Timer::getTimestamp);
    try (var drive = drive(io, state);
        var paths = alignment(drive, state)) {
      tick(drive);
      drive.resetPose(Pose2d.ZERO);
      int[] samples = {0};
      double[] distance = {0};
      var track =
          new DirectDriveToPose(paths, Timer::getTimestamp)
              .withGoalPose(
                  () -> {
                    samples[0]++;
                    if (!Double.isFinite(distance[0])) {
                      return Optional.empty();
                    }
                    return Optional.of(
                        new Pose2d(
                            distance[0] + (samples[0] % 2 == 0 ? .004 : -.004),
                            0,
                            Rotation2d.ZERO));
                  });
      scheduleAndTick(drive, track);
      runUntilFinished(drive, track, 24);
      assertEquals(25, samples[0]);
      assertTrue(track.atGoal());
      assertTrue(Scheduler.getDefault().isRunning(track));
      Scheduler.getDefault().cancel(track);
      tick(drive);
      assertFalse(Scheduler.getDefault().isRunning(track));
      assertFalse(track.atGoal());
      assertTrue(io.stopped);
      distance[0] = .3;
      scheduleAndTick(drive, track);
      runUntilFinished(drive, track, 12);
      assertTrue(io.requestedVelocity.vx > .05);
      distance[0] = Double.NaN;
      tick(drive);
      assertTrue(io.stopped);
      assertFalse(Scheduler.getDefault().isRunning(track));
      assertFalse(track.atGoal());
    }
  }
}
