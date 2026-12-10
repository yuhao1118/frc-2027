// 验证视觉模块逐相机去重、质量过滤及观测交付。
// 合格帧经同一个定位器的位姿、航向和质量检查。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldAssembly;
import frc.robot.localization.Localization;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.FakeDriveIO;
import java.util.ArrayDeque;
import java.util.function.Function;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.RobotState;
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

  // 每个用例用一个全新的定位器；时钟与输入都取暂停的仿真时间。
  private static Localization localization() {
    return new Localization(DriveConfig.combatA(), Timer::getTimestamp, RobotState::isDisabled);
  }

  private static void beginDisabled() {
    SimHooks.pauseTiming();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  // 一个控制周期，顺序与生产一致：先送里程计，再送视觉，最后做健康停车。
  private static void cycle(Drive drive, Vision vision) {
    drive.readInputs();
    vision.updateInputs();
    drive.stopIfUnhealthy();
  }

  private static void advance(Drive drive) {
    for (int i = 0; i < 10; i++) {
      SimHooks.stepTiming(0.01);
      drive.readInputs();
      drive.stopIfUnhealthy();
    }
  }

  // 位姿在 (2.5, 3.0, 30°) 的一帧；标签数、距离和是否带独立航向由参数给出。
  private static FrameObservation frame(
      double time,
      int tagCount,
      double distance,
      boolean independentHeading,
      FrameObservation.SolveStrategy solve) {
    return new FrameObservation(
        0,
        1,
        time,
        time + .01,
        0,
        2.5,
        3.0,
        0,
        0,
        0,
        Math.toRadians(30),
        tagCount,
        distance,
        .9,
        independentHeading,
        solve);
  }

  @Test
  void seedsLocalizationAndFusesExactlyOnceAfterFiltering() {
    // 多标签播种后验证新帧融合，以及重复、旧帧和场地外帧的拒绝。
    beginDisabled();
    var backend = new FakeDriveIO();
    var camera = new FakeVision();
    var localization = localization();
    try (var drive = new Drive(backend, localization);
        var vision = new Vision(camera, FieldAssembly.create(), localization)) {
      advance(drive);
      camera.frame(4, 2);
      cycle(drive, vision);
      assertEquals(4, drive.getPose().getX(), 1e-9);
      assertEquals(30, drive.getRotation().getDegrees(), 1e-6);

      advance(drive);
      camera.frame(4.4, 1);
      cycle(drive, vision);
      assertTrue(drive.getPose().getX() > 4);
      double fused = drive.getPose().getX();
      // 同一帧再读一次是重复帧，不再次融合。
      cycle(drive, vision);
      assertEquals(fused, drive.getPose().getX(), 1e-9);

      // 曝光时刻早于上一帧的帧被拒绝。
      camera.captureTime -= 0.001;
      camera.x = 4.8;
      cycle(drive, vision);
      assertEquals(fused, drive.getPose().getX(), 1e-9);

      advance(drive);
      camera.frame(FieldAssembly.create().getFieldLength() + 1, 2);
      cycle(drive, vision);
      assertEquals(fused, drive.getPose().getX(), 1e-9);
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void connectedButNoFramesDoesNotThrowAndDoesNotPublish() {
    // 连接正常但没有新帧，或相机断连：都不抛异常，定位质量保持只有里程计。
    beginDisabled();
    var camera = new FakeVision();
    camera.setConnected(true);
    var localization = localization();
    try (var drive = new Drive(new FakeDriveIO(), localization);
        var vision = new Vision(camera, FieldAssembly.create(), localization)) {
      cycle(drive, vision);
      assertEquals(Localization.Quality.ODOMETRY, localization.current().quality());
      camera.setConnected(false);
      vision.updateInputs();
      assertEquals(Localization.Quality.ODOMETRY, localization.current().quality());
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void constrainedFrameFusesTranslationOnly() {
    // CONSTRAINED 帧不带独立航向：只融合平移，航向保持陀螺仪给出的角度。
    beginDisabled();
    var frames = new ArrayDeque<FrameObservation>();
    var io =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs inputs) {
            inputs.cameras = new String[] {"test"};
            inputs.connected = new boolean[] {true};
            inputs.frames = frames.toArray(FrameObservation[]::new);
            frames.clear();
          }
        };
    Function<Double, FrameObservation> constrained =
        time -> frame(time, 1, 2, false, FrameObservation.SolveStrategy.CONSTRAINED);
    Function<Double, FrameObservation> multiTag =
        time -> frame(time, 2, 2, true, FrameObservation.SolveStrategy.MULTITAG);
    var localization = localization();
    try (var drive = new Drive(new FakeDriveIO(), localization);
        var vision = new Vision(io, FieldAssembly.create(), localization)) {
      frames.add(constrained.apply(Timer.getTimestamp()));
      cycle(drive, vision);
      assertTrue(drive.getPose().getX() > .1);
      assertEquals(0, drive.getRotation().getDegrees(), 1e-3);

      // 对照：多标签帧带独立航向，禁用时把位姿播种到 30°。
      SimHooks.stepTiming(.1);
      frames.add(multiTag.apply(Timer.getTimestamp()));
      cycle(drive, vision);
      assertEquals(30, drive.getRotation().getDegrees(), 1e-6);
    } finally {
      SimHooks.resumeTiming();
    }
  }
}
