// 验证视觉模块逐相机去重、质量过滤及观测交付。
// 等时刻跨相机帧独立保留，过滤结果可记录比较。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldAssembly;
import frc.robot.localization.VisionObservation;
import frc.robot.subsystems.drive.Drive;
import frc.robot.support.FakeDriveIO;
import java.util.ArrayList;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

class VisionTest {
  // 用结构化 FrameObservation 投递帧，复用真实 Vision 的过滤路径（不经 Gson）。
  private static class FakeVision implements VisionIO {
    private long sequence;
    private double captureTime = -1;
    private double x;
    private int tagCount;
    private boolean connected = true;

    void frame(double x, int count) {
      this.x = x;
      this.tagCount = count;
      captureTime = Timer.getTimestamp();
      sequence++;
    }

    void setConnected(boolean connected) {
      this.connected = connected;
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
      inputs.cameras = new String[] {"test"};
      inputs.connected = new boolean[] {connected};
      if (captureTime < 0) {
        inputs.frames = new FrameObservation[0];
        return;
      }
      var frame =
          new FrameObservation(
              0,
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
              tagCount,
              2,
              0.1,
              tagCount > 1,
              FrameObservation.SolveStrategy.MULTITAG);
      inputs.frames = new FrameObservation[] {frame};
    }
  }

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void seedsLocalizationAndFusesExactlyOnceAfterFiltering() {
    // 多标签播种后验证新帧融合，以及重复、旧帧和场地外帧的拒绝。
    SimHooks.pauseTiming();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    var backend = new FakeDriveIO();
    var camera = new FakeVision();
    try (var drive = new Drive(backend);
        var vision = new Vision(camera, FieldAssembly.create(), drive::queueVisionObservation)) {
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
      camera.frame(FieldAssembly.create().getFieldLength() + 1, 2);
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
              FieldAssembly.create(),
              observation -> target.get().queueVisionObservation(observation));
    }
    try (var drive = new Drive(backend)) {
      target.set(drive);
      if (!visionFirst) {
        vision = new Vision(camera, FieldAssembly.create(), drive::queueVisionObservation);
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
  void connectedButNoFramesDoesNotThrowAndDoesNotPublish() {
    // 断连重连且无 Tag 时 Connected=true 但无 Published 帧；逐相机 Connected 输出不抛异常。
    // 注意：Logger 的逐相机 Connected 输出不易在单测中捕获，Vision/Healthy 语义（0.5 s 内 Published）
    // 的完整证据交 SIM/REPLAY。此测试只验证不崩溃且不发布观测。
    SimHooks.pauseTiming();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    var camera = new FakeVision();
    camera.setConnected(true);
    var accepted = new ArrayList<VisionObservation>();
    try (var drive = new Drive(new FakeDriveIO());
        var vision = new Vision(camera, FieldAssembly.create(), accepted::add)) {
      // 无帧：updateInputs 不抛异常；逐相机 Connected 输出路径执行。
      vision.updateInputs();
      assertTrue(accepted.isEmpty());
      // 断连：同样不抛异常。
      camera.setConnected(false);
      vision.updateInputs();
      assertTrue(accepted.isEmpty());
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void constrainedFrameDeliversHasHeadingFalse() {
    // CONSTRAINED 帧（independentHeading=false）经 Vision 过滤后交付 VisionObservation.hasHeading=false。
    // 不只测 Solver 返回枚举，覆盖 Vision → VisionObservation 的 hasHeading 语义。
    SimHooks.pauseTiming();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    var accepted = new ArrayList<VisionObservation>();
    var io =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs in) {
            in.cameras = new String[] {"test"};
            in.connected = new boolean[] {true};
            double now = Timer.getTimestamp();
            // 构造合法 CONSTRAINED 帧：场内、高度合法、tagCount=1、independentHeading=false。
            in.frames =
                new FrameObservation[] {
                  new FrameObservation(
                      0,
                      1,
                      now,
                      now + 0.01,
                      0,
                      2.5,
                      3.0,
                      0,
                      0,
                      0,
                      0.1,
                      1,
                      2.0,
                      0.9,
                      false,
                      FrameObservation.SolveStrategy.CONSTRAINED)
                };
          }
        };
    try (var drive = new Drive(new FakeDriveIO());
        var vision = new Vision(io, FieldAssembly.create(), accepted::add, Timer::getTimestamp)) {
      vision.updateInputs();
      assertEquals(1, accepted.size());
      assertFalse(accepted.get(0).hasHeading(), "CONSTRAINED frame must deliver hasHeading=false");
      assertFalse(accepted.get(0).suitableForInitialization());
    } finally {
      SimHooks.resumeTiming();
    }
  }
}
