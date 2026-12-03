// 验证 PhotonVision 仿真从独立真值产生标签帧和延迟观测。
// 检查投影与解算流程，保持传感器生成和定位估计分离。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.simulation.PhysicsWorld;
import frc.robot.subsystems.drive.DriveConfig;
import java.nio.file.Path;
import java.util.*;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;

class PhotonPhysicsSimTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void photonProjectionUsesTruePoseAtExposureAndDeliversAllThreeCamerasAfterLatency()
      throws Exception {
    // 模拟相机只投影独立真值，首次曝光需要经过延迟才能交付。
    var drive = DriveConfig.combatA();
    // 唯一 id 隔离 NT 相机名称，避免与其他仿真用例的保留值碰撞。
    var vision = new VisionConfig("iso5", VisionConfig.combatA().cameras());
    var world = new PhysicsWorld(drive, 5);
    world.place(new Pose2d(2.5, 3.5, Rotation2d.ZERO), 0);
    var field = Field.loadFromFile(Path.of("src/main/deploy/fields/practice.json"));
    var time = new AtomicReference<>(0.0);
    try (var sim =
        new VisionIOPhotonVisionSim(
            vision, field, world, time::get, t -> Optional.empty(), world::pose, 5)) {
      var in = new VisionIO.VisionIOInputs();
      sim.updateInputs(in);
      assertEquals(0, in.frames.length);
      var frames = new ArrayList<FrameObservation>();
      var velocities =
          new SwerveDriveKinematics(drive.drive().moduleTranslations())
              .toSwerveModuleVelocities(new ChassisVelocities(.5, 0, .2));
      world.setTargets(velocities, new double[4], new double[4]);

      for (int i = 1; i <= 60; i++) {
        world.step(.004);
        time.set(world.time());
        sim.updateInputs(in);
        frames.addAll(List.of(in.frames));
      }

      // 每帧都与曝光时刻的真值比较，不能使用交付时的车身位置。
      assertTrue(frames.size() >= 12);
      assertEquals(3, frames.stream().map(FrameObservation::cameraIndex).distinct().count());
      var solved = frames.stream().filter(f -> f.tagCount() > 0).toList();
      assertFalse(solved.isEmpty(), "Rear camera should see the two nearby wall tags");
      for (var f : solved) {
        var truth = world.samplePose(f.captureTime()).orElseThrow();
        assertEquals(.06, f.publishTime() - f.captureTime(), 1e-8);
        assertTrue(truth.getTranslation().getDistance(f.pose().getTranslation()) < .08);
      }
    }
  }
}
