// 验证 FollowTrajectory 装载轨迹、整条跟随并在末端 settle 成功。
// 用 DriveIOSim 与注入时钟，保持控制与设备边界一致；不依赖 deploy 轨迹文件。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DriveIOSim;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Translation2d;

class FollowTrajectoryTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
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

  private static void tick(Drive drive, AtomicReference<Double> time) {
    time.set(time.get() + .01);
    drive.readInputs();
    drive.updateLocalization();
  }

  @Test
  void followsStraightLineAndSettlesAtEnd() {
    var time = new AtomicReference<>(0.0);
    var config = DriveConfig.combatA();
    var io = new DriveIOSim(config, time::get, 10);
    var trajectory = straightLine(4);
    try (var drive = new Drive(io, config, time::get, () -> false)) {
      tick(drive, time);
      var auto =
          new FollowTrajectory(
              drive,
              "test",
              () -> Optional.of(trajectory),
              () -> Optional.of(false),
              true,
              time::get);
      auto.initialize();
      for (int i = 0; i < 1500 && !auto.isFinished(); i++) {
        tick(drive, time);
        auto.execute();
      }
      assertEquals(FollowTrajectory.Result.SUCCESS, auto.result());
      var end = io.world().pose().getTranslation();
      assertTrue(end.getDistance(new Translation2d(3, 0)) < 0.1);
      auto.end(false);
    }
  }
}
