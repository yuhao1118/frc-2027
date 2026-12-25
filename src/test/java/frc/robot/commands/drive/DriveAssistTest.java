// 验证到点与朝向辅助的稳定到位、超时、接管及结束行为。
// 用 FakeDriveIO 做纯命令逻辑测试，命令由 v3 调度器驱动；native 集成另测。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Constants;
import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldTransforms;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.FakeDriveIO;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

class DriveAssistTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
    // 占用机构的命令只能在机器人使能时调度；显式通知框架初始化结束。
    DriverStationBackend.observeUserProgramStarting();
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
  void finishSettlesAndTimeoutIsSeparateFromSuccess() {
    // 纯命令逻辑测试：resetPose 到目标验证成功；不可达目标验证超时。
    var io = new FakeDriveIO();
    var poseState = new PoseState(Timer::getTimestamp);
    try (var drive = drive(io, poseState)) {
      tick(drive);
      var target = new Pose2d(1.5, .5, Rotation2d.fromDegrees(30));
      drive.resetPose(target);
      var c =
          new DirectDriveToPose(
              drive,
              poseState,
              () -> target,
              new DriveCommands.Options(
                  DriveCommands.Completion.FINISH,
                  5,
                  .05,
                  Math.toRadians(2),
                  .1,
                  .15,
                  .15,
                  2,
                  3,
                  10),
              Timer::getTimestamp,
              () -> false);
      scheduleAndTick(drive, c);
      runUntilFinished(drive, c, 20);
      assertEquals(DriveCommands.Result.SUCCESS, c.result());

      // 不可达目标：位姿不动，验证超时。
      var impossible =
          new DirectDriveToPose(
              drive,
              poseState,
              () -> new Pose2d(15, 6, Rotation2d.ZERO),
              DriveCommands.Options.settle(),
              Timer::getTimestamp,
              () -> false);
      scheduleAndTick(drive, impossible);
      runUntilFinished(drive, impossible, 110);
      assertEquals(DriveCommands.Result.TIMEOUT, impossible.result());
      assertFalse(impossible.atGoal());
    }
  }

  @Test
  void holdFreezesTargetRemainsActiveAndManualOverrideReleasesIt() {
    // held 冻结开始时的 ZERO 目标；改 supplier 后仍保持原目标。
    var io = new FakeDriveIO();
    var target = new AtomicReference<>(Pose2d.ZERO);
    var override = new AtomicReference<>(false);
    var poseState = new PoseState(Timer::getTimestamp);
    try (var drive = drive(io, poseState)) {
      tick(drive);
      drive.resetPose(Pose2d.ZERO);
      var c =
          new DirectDriveToPose(
              drive,
              poseState,
              target::get,
              DriveCommands.Options.held(),
              Timer::getTimestamp,
              override::get);
      scheduleAndTick(drive, c);
      // 改变 supplier，但 held 冻结开始时的 ZERO 目标。
      target.set(new Pose2d(4, 4, Rotation2d.PI));
      assertEquals(Pose2d.ZERO, c.target());
      // 位姿保持在 ZERO（= 冻结目标），验证稳定到位、held 不结束。
      runUntilFinished(drive, c, 100);
      assertTrue(c.atGoal());
      assertTrue(Scheduler.getDefault().isRunning(c));
      override.set(true);
      tick(drive);
      assertFalse(Scheduler.getDefault().isRunning(c));
      assertEquals(DriveCommands.Result.MANUAL_OVERRIDE, c.result());
    }
  }

  @Test
  void cancellingRecordsCancelledResult() {
    // 被取消时记录取消结果，而不是成功或超时。
    var io = new FakeDriveIO();
    var poseState = new PoseState(Timer::getTimestamp);
    try (var drive = drive(io, poseState)) {
      tick(drive);
      drive.resetPose(Pose2d.ZERO);
      var c =
          new DirectDriveToPose(
              drive,
              poseState,
              () -> new Pose2d(4, 4, Rotation2d.PI),
              DriveCommands.Options.held(),
              Timer::getTimestamp,
              () -> false);
      scheduleAndTick(drive, c);
      Scheduler.getDefault().cancel(c);
      assertEquals(DriveCommands.Result.CANCELLED, c.result());
    }
  }

  @Test
  void headingVelocityLimitsBothDirectionsAndBrakesFromPreviousCommand() {
    try (var drive = drive(new FakeDriveIO(), new PoseState(Timer::getTimestamp))) {
      double step = 2.0 * drive.controlPeriod();
      assertEquals(step, DriveCommands.headingVelocity(drive, 0, Math.PI, 2.0), 1e-12);
      assertEquals(-step, DriveCommands.headingVelocity(drive, 0, -Math.PI, 2.0), 1e-12);
      assertEquals(1.0 - step, DriveCommands.headingVelocity(drive, 1.0, 0, 2.0), 1e-12);
      assertEquals(0, DriveCommands.headingVelocity(drive, step / 2, 0, 2.0), 1e-12);
    }
  }

  @Test
  void headingVelocityCapsTargetAtDriveLimit() {
    try (var drive = drive(new FakeDriveIO(), new PoseState(Timer::getTimestamp))) {
      double max = drive.driveModel().maxOmega();
      assertEquals(
          max,
          DriveCommands.headingVelocity(drive, max, Math.PI, Drive.HEADING_ACCELERATION),
          1e-12);
      assertEquals(
          -max,
          DriveCommands.headingVelocity(drive, -max, -Math.PI, Drive.HEADING_ACCELERATION),
          1e-12);
    }
  }

  @Test
  void headingWrapsAndDriverTurningEndsAssist() {
    // 179° 与 -179° 只差 2°，验证航向缠绕；驾驶员转向即释放。
    var io = new FakeDriveIO();
    var request =
        new AtomicReference<>(new DriveRequest(true, .3, 0, 0, false, false, Rotation2d.ZERO));
    var poseState = new PoseState(Timer::getTimestamp);
    try (var drive = drive(io, poseState)) {
      tick(drive);
      drive.resetPose(new Pose2d(0, 0, Rotation2d.fromDegrees(179)));
      var command =
          new DriveWithHeading(drive, poseState, request::get, () -> Rotation2d.fromDegrees(-179));
      Scheduler.getDefault().schedule(command);
      // 模拟到达目标航向。
      drive.resetPose(new Pose2d(0, 0, Rotation2d.fromDegrees(-179)));
      for (int i = 0; i < 100; i++) {
        tick(drive);
      }
      assertTrue(Scheduler.getDefault().isRunning(command));
      assertTrue(
          Math.abs(Rotation2d.fromDegrees(-179).minus(poseState.getRotation()).getDegrees()) < 2);
      request.set(new DriveRequest(true, .3, 0, .3, false, false, Rotation2d.ZERO));
      tick(drive);
      assertFalse(Scheduler.getDefault().isRunning(command));
    }
  }

  @Test
  void allianceFlipIsAnInvolution() {
    var pose = new Pose2d(2, 3, Rotation2d.fromDegrees(25));
    assertEquals(pose, FieldTransforms.forAlliance(FieldTransforms.forAlliance(pose, true), true));
  }

  @Test
  void approachAdvancesOnceBeforeFinalStability() {
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);
    try (var drive = drive(io, pose)) {
      tick(drive);
      drive.resetPose(new Pose2d(1, 3, Rotation2d.ZERO));
      var goal = FieldTransforms.alignmentPose(false);
      var target = new AtomicReference<>(goal);
      var align =
          new DirectDriveToPose(
              drive,
              pose,
              target::get,
              DriveCommands.Options.held(),
              Timer::getTimestamp,
              () -> false,
              FieldAssembly.create(),
              .6);
      scheduleAndTick(drive, align);
      target.set(FieldTransforms.alignmentPose(true));
      assertEquals(2.4, align.target().getX(), 1e-9);
      drive.resetPose(align.target());
      tick(drive);
      assertEquals(goal, align.target());
      assertFalse(align.atGoal());
      drive.resetPose(new Pose2d(2.2, 3, Rotation2d.ZERO));
      tick(drive);
      assertEquals(goal, align.target());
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
    try (var drive = drive(io, pose)) {
      tick(drive);
      drive.resetPose(Pose2d.ZERO);
      var field = FieldAssembly.create();
      var invalid =
          new DirectDriveToPose(
              drive,
              pose,
              () -> new Pose2d(.3, 2, Rotation2d.ZERO),
              DriveCommands.Options.held(),
              Timer::getTimestamp,
              () -> false,
              field,
              .6);
      drive.resetPose(new Pose2d(-1, 2, Rotation2d.ZERO));
      scheduleAndTick(drive, invalid);
      assertEquals(DriveCommands.Result.FAULT, invalid.result());
      assertTrue(io.stopped);
      drive.resetPose(new Pose2d(1, 3, Rotation2d.ZERO));
      var far =
          new DirectDriveToPose(
              drive,
              pose,
              () -> FieldTransforms.alignmentPose(false),
              DriveCommands.Options.held(),
              Timer::getTimestamp,
              () -> false,
              field,
              .6);
      scheduleAndTick(drive, far);
      runUntilFinished(drive, far, 480);
      drive.resetPose(far.target());
      runUntilFinished(drive, far, 30);
      assertEquals(DriveCommands.Result.TIMEOUT, far.result());
      assertTrue(io.stopped);
    }
  }

  @Test
  void timeoutStopsBothButOnlyDirectDriveSendsTheLastVelocity() {
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);
    try (var drive = drive(io, pose)) {
      tick(drive);
      drive.resetPose(Pose2d.ZERO);
      var goal = new Pose2d(1, 1, Rotation2d.ZERO);
      var now = new AtomicReference<>(0.);
      var direct =
          new DirectDriveToPose(
              drive, pose, () -> goal, DriveCommands.Options.held(), now::get, () -> false);
      scheduleAndTick(drive, direct);
      int before = io.velocityWrites;
      now.set(5.);
      tick(drive);
      assertEquals(DriveCommands.Result.TIMEOUT, direct.result());
      assertEquals(before + 1, io.velocityWrites);
      assertTrue(io.stopped);

      var reads = new AtomicInteger();
      var assist =
          new AssistDriveAlongLine(
              drive,
              pose,
              () -> {
                reads.incrementAndGet();
                return new DriveRequest(true, .5, 0, 0, false, false, Rotation2d.ZERO);
              },
              goal,
              now::get);
      scheduleAndTick(drive, assist);
      before = io.velocityWrites;
      int previousReads = reads.get();
      now.set(10.);
      tick(drive);
      assertEquals(DriveCommands.Result.TIMEOUT, assist.result());
      assertEquals(previousReads + 1, reads.get());
      assertEquals(before, io.velocityWrites);
      assertTrue(io.stopped);
    }
  }

  @Test
  void lateralOverrideUsesRawIntentInTheCorrectFrame() {
    var x = Rotation2d.ZERO;
    var y = Rotation2d.CCW_90DEG;
    var forward = new DriveRequest(true, 1, 0, 0, false, false, x);
    assertFalse(DriveCommands.lateralOverride(forward, y, x));
    assertTrue(DriveCommands.lateralOverride(forward, y, y));
    var robot = new DriveRequest(true, -1, 0, 0, true, false, x);
    assertFalse(DriveCommands.lateralOverride(robot, y, y));
    assertTrue(DriveCommands.lateralOverride(robot, y, x));
    var reset = new DriveRequest(true, 1, 0, 0, false, true, y);
    assertFalse(DriveCommands.lateralOverride(reset, x, y));
    assertTrue(DriveCommands.lateralOverride(reset, x, x));
    assertFalse(
        DriveCommands.lateralOverride(
            new DriveRequest(true, 1, 0, 0, false, false, Rotation2d.PI), x, Rotation2d.PI));
    assertFalse(
        DriveCommands.lateralOverride(new DriveRequest(true, 0, .25, .15, false, false, x), x, x));
    assertTrue(
        DriveCommands.lateralOverride(new DriveRequest(true, 0, .251, 0, false, true, x), x, x));
  }

  @Test
  void lateralAllowsTravelAndRestartsTimeoutOnlyWhenLineIsLost() {
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);
    try (var drive = drive(io, pose)) {
      tick(drive);
      drive.resetPose(new Pose2d(1, 3, Rotation2d.ZERO));
      io.measuredVelocity = new ChassisVelocities(1, 0, 0);
      var request =
          new AtomicReference<>(new DriveRequest(true, 1, 0, 0, false, false, Rotation2d.ZERO));
      var align =
          new AssistDriveAlongLine(
              drive, pose, request::get, FieldTransforms.alignmentPose(false), Timer::getTimestamp);
      scheduleAndTick(drive, align);
      runUntilFinished(drive, align, 530);
      assertTrue(align.onLine());
      assertEquals(2, io.requestedVelocity.vx, .03);
      request.set(new DriveRequest(true, -1, 0, 0, false, true, Rotation2d.ZERO));
      runUntilFinished(drive, align, 130);
      assertEquals(-.5, io.requestedVelocity.vx, .03);
      io.measuredVelocity = new ChassisVelocities();
      drive.resetPose(new Pose2d(1, 2, Rotation2d.ZERO));
      request.set(new DriveRequest(true, 0, 0, 0, false, true, Rotation2d.ZERO));
      runUntilFinished(drive, align, 90);
      assertFalse(align.onLine());
      assertEquals(0, io.requestedVelocity.vx, .02);
      assertEquals(.25, io.requestedVelocity.vy, .03);
      runUntilFinished(drive, align, 430);
      assertEquals(DriveCommands.Result.TIMEOUT, align.result());
      assertTrue(io.stopped);
    }
  }
}
