// 验证 FollowTrajectory 装载轨迹、整条跟随并在末端 settle 成功。
// 用 FakeDriveIO 做纯命令逻辑测试，命令由 v3 调度器驱动；native 集成另测。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.Constants;
import frc.robot.field.FieldAssembly;
import frc.robot.robotstate.PoseState;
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
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

class FollowTrajectoryTest {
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
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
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

  // 直线轨迹 (0,0)→(3,0)，五次时间律起止零速；无事件，末端自动补 settle。
  private static Trajectory<SwerveSample> straightLine(double duration) {
    var samples = new ArrayList<SwerveSample>();
    int intervals = (int) Math.round(duration / 0.01);
    for (int i = 0; i <= intervals; i++) {
      double t = i * 0.01;
      double z = t / duration;
      double u = 10 * z * z * z - 15 * z * z * z * z + 6 * z * z * z * z * z;
      double dudt = (30 * z * z - 60 * z * z * z + 30 * z * z * z * z) / duration;
      samples.add(
          new SwerveSample(t, 3 * u, 0, 0, 3 * dudt, 0, 0, 0, 0, 0, new double[4], new double[4]));
    }
    return new Trajectory<>("test", samples, List.of(0), List.of());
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

  @Test
  void followsStraightLineAndSettlesAtEnd() {
    // 纯命令逻辑测试：沿轨迹 sample 调 resetPose 提供状态机输入，验证 SUCCESS。
    var io = new FakeDriveIO();
    var trajectory = straightLine(4);
    var poseState = new PoseState(Timer::getTimestamp);
    try (var drive = drive(io, poseState)) {
      tick(drive);
      var auto =
          new FollowTrajectory(
              drive,
              poseState,
              "test",
              () -> Optional.of(trajectory),
              () -> Optional.of(Alliance.BLUE),
              true,
              Timer::getTimestamp);
      // 首个周期装载轨迹并把位姿设到起点。
      Scheduler.getDefault().schedule(auto);
      tick(drive);
      // 沿 sample 推进位姿让跟随器过门。
      double totalTime = trajectory.getTotalTime();
      for (int i = 0; i < 500 && Scheduler.getDefault().isRunning(auto); i++) {
        tick(drive);
        double t = Math.min((i + 1) * Constants.LOOP_PERIOD_SECONDS, totalTime);
        drive.resetPose(trajectory.sampleAt(t, false).orElseThrow().getPose());
      }
      assertEquals(FollowTrajectory.Result.SUCCESS, auto.result());
    }
  }

  @Test
  void interruptedRetriesDoNotConsumeTheNextRunOrTriggerAGate() {
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);
    var scheduler = Scheduler.getDefault();
    var path = straightLine(4);
    boolean[] rejected = {false};
    int[] gates = {0};
    try (var drive = drive(io, pose)) {
      tick(drive);
      var auto =
          new FollowTrajectory(
                  drive,
                  pose,
                  "test",
                  () -> Optional.of(path),
                  () -> Optional.of(Alliance.BLUE),
                  true,
                  Timer::getTimestamp)
              .withStallRecovery()
              .onGate(1, () -> gates[0]++)
              .abortWhen(() -> rejected[0]);

      reachRetry(auto, io, drive);
      scheduler.cancel(auto);
      tick(drive);
      assertEquals(FollowTrajectory.Result.CANCELLED, auto.result());
      assertTrue(io.stopped);

      reachRetry(auto, io, drive);
      rejected[0] = true;
      tick(drive);
      assertEquals(FollowTrajectory.Reason.REQUEST_FAILED, auto.reason());
      assertTrue(io.stopped);
      rejected[0] = false;

      reachRetry(auto, io, drive);
      io.connected = false;
      tick(drive);
      assertEquals(FollowTrajectory.Reason.POSE_UNHEALTHY, auto.reason());
      assertTrue(io.stopped);
      io.connected = true;
      tick(drive);
      assertFalse(scheduler.isRunning(auto));

      reachRetry(auto, io, drive);
      for (int i = 0; i < 200 && scheduler.isRunning(auto); i++) tick(drive);
      assertEquals(FollowTrajectory.Reason.BLOCKED, auto.reason());
      assertEquals(FollowTrajectory.Result.FAULT, auto.result());
      assertTrue(io.stopped);
      assertFalse(scheduler.isRunning(auto));
      assertEquals(0, gates[0]);
      assertEquals(4, io.resets, "重试期间不得重置位姿");
    }
  }

  private static void reachRetry(FollowTrajectory auto, FakeDriveIO io, Drive drive) {
    Scheduler.getDefault().schedule(auto);
    boolean moving = false;
    boolean paused = false;
    for (int i = 0; i < 300; i++) {
      tick(drive);
      assertEquals(FollowTrajectory.Result.RUNNING, auto.result());
      if (io.requestedVelocity.vx > .6) moving = true;
      if (moving && io.stopped) paused = true;
      if (paused && io.requestedVelocity.vx > .05) return;
    }
    fail("未观察到行驶、暂停、低速重试");
  }

  @Test
  void staleOdometryStopsAndDoesNotResume() {
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);
    try (var drive = drive(io, pose)) {
      tick(drive);
      var path = straightLine(4);
      var auto =
          new FollowTrajectory(
              drive,
              pose,
              "test",
              () -> Optional.of(path),
              () -> Optional.of(Alliance.BLUE),
              true,
              Timer::getTimestamp);
      Scheduler.getDefault().schedule(auto);
      tick(drive);
      io.timestampOffset = -0.3;
      for (int i = 0; i < 15; i++) {
        tick(drive);
      }
      assertEquals(FollowTrajectory.Result.FAULT, auto.result());
      io.timestampOffset = 0;
      tick(drive);
      assertTrue(io.stopped);
      assertFalse(Scheduler.getDefault().isRunning(auto));
    }
  }

  @Test
  void unknownAllianceRejectsAndRedStartsOnRedSide() {
    // 未知联盟：首个周期即结束且不重置原位姿；已知红方：换边后起点落在红方半场。
    var io = new FakeDriveIO();
    var trajectory = straightLine(4);
    var poseState = new PoseState(Timer::getTimestamp);
    try (var drive = drive(io, poseState)) {
      tick(drive);
      var unknownStart = poseState.getPose();
      var unknown =
          new FollowTrajectory(
              drive,
              poseState,
              "test",
              () -> Optional.of(trajectory),
              () -> Optional.empty(),
              true,
              Timer::getTimestamp);
      Scheduler.getDefault().schedule(unknown);
      tick(drive);
      assertEquals(FollowTrajectory.Result.UNKNOWN_ALLIANCE, unknown.result());
      assertFalse(Scheduler.getDefault().isRunning(unknown));
      assertEquals(unknownStart, poseState.getPose());

      var red =
          new FollowTrajectory(
              drive,
              poseState,
              "test",
              () -> Optional.of(trajectory),
              () -> Optional.of(Alliance.RED),
              true,
              Timer::getTimestamp);
      Scheduler.getDefault().schedule(red);
      tick(drive);
      // 不重复实现几何：直接比对官方换边后的起点，并确认它落在红方半场。
      var redStart = poseState.getPose();
      assertEquals(trajectory.flipped().getInitialPose(false).orElseThrow(), redStart);
      assertTrue(redStart.getX() > FieldAssembly.create().getFieldLength() / 2);
      Scheduler.getDefault().cancel(red);
    }
  }
}
