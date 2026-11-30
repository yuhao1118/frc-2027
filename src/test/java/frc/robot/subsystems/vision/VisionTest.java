// 验证视觉模块逐相机去重、质量过滤及观测交付。
// 等时刻跨相机帧独立保留，过滤结果可记录比较。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.drive.Drive;
import frc.robot.support.FakeDriveIO;
import java.nio.file.Path;
import java.util.Optional;
import java.util.Set;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

class VisionTest {
  private static class FakeVision implements VisionIO {
    long timestamp;
    double[] packet;

    @Override
    public void updateInputs(VisionIOInputs inputs) {
      inputs.frameTimestampNs = timestamp;
      inputs.botpose = packet;
    }

    void frame(double x, int count) {
      timestamp = Math.round(Timer.getTimestamp() * 1e9);
      packet = LimelightFrameTest.packet(count, 2, 0.1);
      packet[0] = x;
    }
  }

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void seedsLocalizationAndFusesExactlyOnceAfterFiltering() {
    // 多标签播种后验证新帧融合，以及重复、旧帧和离群观测的拒绝。
    SimHooks.pauseTiming();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    var backend = new FakeDriveIO();
    var camera = new FakeVision();
    try (var drive = new Drive(backend);
        var vision =
            new Vision(
                camera,
                Optional.of(new VisionField(16, 8, Set.of(1, 2))),
                drive::queueVisionObservation)) {
      advance(drive);
      camera.frame(4, 2);
      vision.updateInputs();
      drive.readInputs();
      drive.updateLocalization();
      assertEquals(4, drive.getPose().getX(), 1e-9);
      assertEquals(30, drive.getRotation().getDegrees(), 1e-6);

      advance(drive);
      camera.frame(4.4, 1);
      vision.updateInputs();
      drive.readInputs();
      drive.updateLocalization();
      assertTrue(drive.getPose().getX() > 4);
      double fused = drive.getPose().getX();
      vision.updateInputs();
      drive.readInputs();
      drive.updateLocalization();
      assertEquals(fused, drive.getPose().getX(), 1e-9);

      camera.timestamp -= 1_000_000;
      camera.packet[0] = 4.8;
      vision.updateInputs();
      drive.readInputs();
      drive.updateLocalization();
      assertEquals(fused, drive.getPose().getX(), 1e-9);

      advance(drive);
      camera.frame(14, 2);
      vision.updateInputs();
      drive.readInputs();
      drive.updateLocalization();
      assertEquals(fused, drive.getPose().getX(), 1e-9);
    } finally {
      SimHooks.resumeTiming();
    }
  }

  private static void advance(Drive drive) {
    for (int i = 0; i < 10; i++) {
      SimHooks.stepTiming(0.01);
      drive.readInputs();
      drive.updateLocalization();
    }
  }

  @ParameterizedTest
  @ValueSource(booleans = {true, false})
  void schedulerFusesVisionRegardlessOfSubsystemRegistrationOrder(boolean visionFirst) {
    // 改变模块注册顺序，显式输入与融合顺序仍产生相同定位结果。
    SimHooks.pauseTiming();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    var camera = new FakeVision();
    var target = new AtomicReference<Drive>();
    var backend = new FakeDriveIO();
    Vision vision = null;
    if (visionFirst) {
      vision =
          new Vision(
              camera,
              Optional.of(new VisionField(16, 8, Set.of(1, 2))),
              observation -> target.get().queueVisionObservation(observation));
    }
    try (var drive = new Drive(backend)) {
      target.set(drive);
      if (!visionFirst) {
        vision =
            new Vision(
                camera,
                Optional.of(new VisionField(16, 8, Set.of(1, 2))),
                drive::queueVisionObservation);
      }

      for (int i = 0; i < 20; i++) {
        SimHooks.stepTiming(0.01);
        camera.frame(4, 2);
        drive.readInputs();
        vision.updateInputs();
        drive.updateLocalization();
        CommandScheduler.getInstance().run();
      }
      assertEquals(4, drive.getPose().getX(), 1e-9);
      assertEquals(30, drive.getRotation().getDegrees(), 1e-6);
    } finally {
      if (vision != null) {
        vision.close();
      }
      SimHooks.resumeTiming();
    }
  }

  @Test
  void loadsWpilibFieldJsonWithoutDependingOnAnInvented2027Layout(@TempDir Path temp)
      throws Exception {
    // Existing field is only a serialization fixture, never the robot's default competition field.
    var source = Field.loadField(Fields.FRC_2025_REEFSCAPE_WELDED);
    var file = temp.resolve("field.json");
    source.serialize(file);
    var loaded = VisionField.load(file);
    assertEquals(source.getFieldLength(), loaded.length(), 1e-9);
    assertEquals(source.getFieldWidth(), loaded.width(), 1e-9);
    assertEquals(source.getTags().size(), loaded.tagIds().size());
  }
}
