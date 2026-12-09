// 验证 FollowTrajectory 装载轨迹、整条跟随并在末端 settle 成功。
// 用 FakeDriveIO 做纯命令逻辑测试，native 集成另测。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.Constants;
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
import org.wpilib.driverstation.Alliance;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

class FollowTrajectoryTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void pauseTiming() {
    SimHooks.pauseTiming();
  }

  @AfterEach
  void resumeTiming() {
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

  private static void tick(Drive drive) {
    SimHooks.stepTiming(Constants.LOOP_PERIOD_SECONDS);
    drive.readInputs();
    drive.updateLocalization();
  }

  @Test
  void followsStraightLineAndSettlesAtEnd() {
    // 纯命令逻辑测试：沿轨迹 sample 调 resetPose 提供状态机输入，验证 SUCCESS。
    var io = new FakeDriveIO();
    var trajectory = straightLine(4);
    try (var drive = new Drive(io, DriveConfig.combatA(), Timer::getTimestamp, () -> false)) {
      tick(drive);
      var auto =
          new FollowTrajectory(
              drive,
              "test",
              () -> Optional.of(trajectory),
              () -> Optional.of(Alliance.BLUE),
              true,
              Timer::getTimestamp);
      auto.initialize();
      // resetStart 已把位姿设到起点；沿 sample 推进位姿让跟随器过门。
      double totalTime = trajectory.getTotalTime();
      for (int i = 0; i < 500 && !auto.isFinished(); i++) {
        tick(drive);
        double t = Math.min((i + 1) * Constants.LOOP_PERIOD_SECONDS, totalTime);
        drive.resetPose(trajectory.sampleAt(t, false).orElseThrow().getPose());
        auto.execute();
      }
      assertEquals(FollowTrajectory.Result.SUCCESS, auto.result());
      auto.end(false);
    }
  }

  @Test
  void unknownAllianceRejectsAndRedMirrorsStartPose() {
    // 未知联盟：initialize 立即结束且不重置原位姿；已知红方：按官方 mirrorY 重置起点。
    var io = new FakeDriveIO();
    var trajectory = straightLine(4);
    try (var drive = new Drive(io, DriveConfig.combatA(), Timer::getTimestamp, () -> false)) {
      tick(drive);
      var unknownStart = drive.getPose();
      var unknown =
          new FollowTrajectory(
              drive,
              "test",
              () -> Optional.of(trajectory),
              () -> Optional.empty(),
              true,
              Timer::getTimestamp);
      unknown.initialize();
      assertEquals(FollowTrajectory.Result.UNKNOWN_ALLIANCE, unknown.result());
      assertTrue(unknown.isFinished());
      assertEquals(unknownStart, drive.getPose());
      unknown.end(false);

      var red =
          new FollowTrajectory(
              drive,
              "test",
              () -> Optional.of(trajectory),
              () -> Optional.of(Alliance.RED),
              true,
              Timer::getTimestamp);
      red.initialize();
      // 不重复实现几何：直接比对官方 mirrorY 后的起点。
      assertEquals(trajectory.mirrorY().getInitialPose(false).orElseThrow(), drive.getPose());
      red.end(false);
    }
  }
}
