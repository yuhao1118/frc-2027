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
  // 用 CameraFrame JSON 投递帧，复用真实 Vision 的解码与过滤路径。
  private static class FakeVision implements VisionIO {
    private long sequence;
    private double captureTime = -1;
    private double x;
    private int tagCount;

    void frame(double x, int count) {
      this.x = x;
      this.tagCount = count;
      captureTime = Timer.getTimestamp();
      sequence++;
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
      if (captureTime < 0) {
        inputs.frames = new String[0];
        return;
      }
      int[] tags = new int[tagCount];
      for (int i = 0; i < tagCount; i++) {
        tags[i] = i + 1;
      }
      var frame =
          new CameraFrame(
              "test",
              sequence,
              captureTime,
              captureTime,
              0,
              x,
              0,
              0.3,
              0,
              0,
              Math.toRadians(30),
              tags,
              2,
              0.1,
              tagCount > 1,
              "MultiTag");
      inputs.frames = new String[] {frame.json()};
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

      camera.captureTime -= 0.001;
      camera.x = 4.8;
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
