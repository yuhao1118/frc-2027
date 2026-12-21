// 验证视觉模块逐相机去重、质量过滤及观测交付。
// 合格帧经底盘位姿估计器的位姿与航向检查。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldAssembly;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.vision.FrameObservation.SolveStrategy;
import frc.robot.support.FakeDriveIO;
import java.util.ArrayDeque;
import java.util.Arrays;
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
              SolveStrategy.MULTITAG);
      inputs.frames = new FrameObservation[] {frame};
    }
  }

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  // 每个用例取暂停的仿真时间；首次多标签观测只在禁用时播种。
  private static void beginDisabled() {
    SimHooks.pauseTiming();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  // 一个控制周期，顺序与生产一致：先更新里程计，再融合视觉，发布状态，最后做健康停车。
  private static void cycle(Drive drive, Vision vision) {
    drive.readInputs();
    vision.updateInputs();
    drive.publishState();
    drive.stopIfUnhealthy();
  }

  // 每个用例独立的底盘；位姿读取走与它一起创建的 PoseState。
  private static Drive drive(PoseState poseState) {
    return new Drive(
        new FakeDriveIO(),
        DriveConfig.combatA(),
        RobotState::isDisabled,
        Timer::getTimestamp,
        poseState);
  }

  private static void advance(Drive drive) {
    for (int i = 0; i < 10; i++) {
      SimHooks.stepTiming(0.01);
      drive.readInputs();
      drive.publishState();
      drive.stopIfUnhealthy();
    }
  }

  // 位姿在 (2.5, 3.0, 30°) 的一帧；标签数、距离和是否带独立航向由参数给出。
  private static FrameObservation frame(
      double time, int tagCount, double distance, boolean independentHeading, SolveStrategy solve) {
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
        .05,
        independentHeading,
        solve);
  }

  @Test
  void seedsPoseAndFusesExactlyOnceAfterFiltering() {
    // 多标签播种后验证新帧融合，以及重复、旧帧和场地外帧的拒绝。
    beginDisabled();
    var backend = new FakeDriveIO();
    var camera = new FakeVision();
    var poseState = new PoseState(Timer::getTimestamp);
    try (var drive =
            new Drive(
                backend,
                DriveConfig.combatA(),
                RobotState::isDisabled,
                Timer::getTimestamp,
                poseState);
        var vision = new Vision(camera, FieldAssembly.create(), drive)) {
      advance(drive);
      camera.frame(4, 2);
      cycle(drive, vision);
      assertEquals(4, poseState.getPose().getX(), 1e-9);
      assertEquals(30, poseState.getRotation().getDegrees(), 1e-6);

      advance(drive);
      camera.frame(4.4, 1);
      cycle(drive, vision);
      assertTrue(poseState.getPose().getX() > 4);
      double fused = poseState.getPose().getX();
      // 同一帧再读一次是重复帧，不再次融合。
      cycle(drive, vision);
      assertEquals(fused, poseState.getPose().getX(), 1e-9);

      // 曝光时刻早于上一帧的帧被拒绝。
      camera.captureTime -= 0.001;
      camera.x = 4.8;
      cycle(drive, vision);
      assertEquals(fused, poseState.getPose().getX(), 1e-9);

      advance(drive);
      camera.frame(FieldAssembly.create().getFieldLength() + 1, 2);
      cycle(drive, vision);
      assertEquals(fused, poseState.getPose().getX(), 1e-9);
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void connectedButNoFramesDoesNotThrowAndKeepsPose() {
    // 连接正常但没有新帧，或相机断连：都不抛异常，位姿估计保持可用，位姿不动。
    beginDisabled();
    var camera = new FakeVision();
    camera.setConnected(true);
    var poseState = new PoseState(Timer::getTimestamp);
    try (var drive = drive(poseState);
        var vision = new Vision(camera, FieldAssembly.create(), drive)) {
      cycle(drive, vision);
      assertTrue(poseState.healthy());
      assertEquals(0, poseState.getPose().getX(), 1e-9);
      assertEquals(0, poseState.getPose().getRotation().getRadians(), 1e-9);
      camera.setConnected(false);
      vision.updateInputs();
      assertTrue(poseState.healthy());
      assertEquals(0, poseState.getPose().getX(), 1e-9);
      assertEquals(0, poseState.getPose().getRotation().getRadians(), 1e-9);
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void constrainedFrameFusesTranslationOnly() {
    singleTagBeforeMultiTag(SolveStrategy.CONSTRAINED);
  }

  @Test
  void singleTagHeadingCannotClaimTheFirstMultiTagSeed() {
    singleTagBeforeMultiTag(SolveStrategy.SINGLE_TAG_PNP);
  }

  private static VisionIO queuedCameras(ArrayDeque<FrameObservation> frames, String... cameras) {
    return new VisionIO() {
      @Override
      public void updateInputs(VisionIOInputs inputs) {
        inputs.cameras = cameras;
        inputs.connected = new boolean[cameras.length];
        Arrays.fill(inputs.connected, true);
        inputs.frames = frames.toArray(FrameObservation[]::new);
        frames.clear();
      }
    };
  }

  @Test
  void conflictAtFifthExposureBlocksBothCameraOrders() {
    assertFalse(preciseAfterFiveExposures(0, SolveStrategy.MULTITAG, .30));
    assertFalse(preciseAfterFiveExposures(1, SolveStrategy.MULTITAG, .30));
  }

  @Test
  void simultaneousSingleAndMultiTagCountAsMultiInBothOrders() {
    assertTrue(preciseAfterFiveExposures(0, SolveStrategy.FREE_HEADING_SINGLE_TAG, 0));
    assertTrue(preciseAfterFiveExposures(1, SolveStrategy.FREE_HEADING_SINGLE_TAG, 0));
  }

  @Test
  void agreeingMultiTagCamerasAllowAlignmentInBothOrders() {
    assertTrue(preciseAfterFiveExposures(0, SolveStrategy.MULTITAG, 0));
    assertTrue(preciseAfterFiveExposures(1, SolveStrategy.MULTITAG, 0));
  }

  // 使能后静止在原点。前相机始终多标签，后相机可在第 5 次曝光发生偏差。
  private boolean preciseAfterFiveExposures(
      int frontIndex, SolveStrategy rearSolve, double finalRearX) {
    SimHooks.pauseTiming();
    var names = new String[2];
    names[frontIndex] = "front";
    names[1 - frontIndex] = "rear";
    var frames = new ArrayDeque<FrameObservation>();
    var state = new PoseState(Timer::getTimestamp);
    try (var drive =
            new Drive(
                new FakeDriveIO(), DriveConfig.combatA(), () -> false, Timer::getTimestamp, state);
        var vision = new Vision(queuedCameras(frames, names), FieldAssembly.create(), drive)) {
      for (int exposure = 1; exposure <= 5; exposure++) {
        SimHooks.stepTiming(.08);
        double rearX = exposure == 5 ? finalRearX : 0;
        frames.add(stationaryFrame(frontIndex, exposure, SolveStrategy.MULTITAG, 0));
        frames.add(stationaryFrame(1 - frontIndex, exposure, rearSolve, rearX));
        cycle(drive, vision);
        if (exposure < 5) {
          assertFalse(state.precise());
        }
      }
      return state.precise();
    } finally {
      SimHooks.resumeTiming();
    }
  }

  private static FrameObservation stationaryFrame(
      int camera, int sequence, SolveStrategy strategy, double x) {
    double time = Timer.getTimestamp();
    int tags = strategy == SolveStrategy.MULTITAG ? 2 : 1;
    return new FrameObservation(
        camera, sequence, time, time, 0, x, 0, 0, 0, 0, 0, tags, 1.5, .05, true, strategy);
  }

  @Test
  void onlyQualifiedIndependentSingleTagsCanEstablishReference() {
    verifySingleTagSequence(SolveStrategy.FREE_HEADING_SINGLE_TAG, true, true);
    verifySingleTagSequence(SolveStrategy.QUALIFIED_SINGLE_TAG_PNP, true, true);
    verifySingleTagSequence(SolveStrategy.SINGLE_TAG_PNP, true, false);
    verifySingleTagSequence(SolveStrategy.LOWEST_AMBIGUITY, true, false);
    verifySingleTagSequence(SolveStrategy.CONSTRAINED, false, false);
    verifySingleTagSequence(SolveStrategy.HEADING_ASSISTED_SINGLE_TAG, false, false);
  }

  private void verifySingleTagSequence(
      SolveStrategy strategy, boolean independent, boolean qualifies) {
    beginDisabled();
    var frames = new ArrayDeque<FrameObservation>();
    var poseState = new PoseState(Timer::getTimestamp);
    try (var drive = drive(poseState);
        var vision = new Vision(queuedCameras(frames, "test"), FieldAssembly.create(), drive)) {
      for (int i = 0; i < 150; i++) {
        SimHooks.stepTiming(.04);
        frames.add(frame(Timer.getTimestamp(), 1, 1, independent, strategy));
        cycle(drive, vision);
        if (i < 20 || !qualifies) {
          assertFalse(poseState.precise(), strategy.name());
        }
      }
      assertEquals(qualifies, poseState.precise(), strategy.name());
      assertEquals(2.5, poseState.getPose().getX(), .01);
      if (independent) {
        assertEquals(30, poseState.getRotation().getDegrees(), .01);
      } else {
        assertEquals(0, poseState.getRotation().getDegrees(), .01);
      }
    } finally {
      SimHooks.resumeTiming();
    }
  }

  private void singleTagBeforeMultiTag(SolveStrategy first) {
    beginDisabled();
    var frames = new ArrayDeque<FrameObservation>();
    var io = queuedCameras(frames, "test");
    boolean independentHeading = first == SolveStrategy.SINGLE_TAG_PNP;
    var poseState = new PoseState(Timer::getTimestamp);
    try (var drive = drive(poseState);
        var vision = new Vision(io, FieldAssembly.create(), drive)) {
      frames.add(frame(Timer.getTimestamp(), 1, 2, independentHeading, first));
      cycle(drive, vision);
      assertTrue(poseState.getPose().getX() > .1);
      if (independentHeading) {
        assertTrue(poseState.getRotation().getDegrees() > 0);
      } else {
        assertEquals(0, poseState.getRotation().getDegrees(), 1e-3);
      }
      assertTrue(poseState.healthy());
      assertFalse(poseState.precise());

      // 同一静止位置，40 ms 后的多标签仍应建立完整场地基准。
      SimHooks.stepTiming(.04);
      frames.add(frame(Timer.getTimestamp(), 2, 2, true, SolveStrategy.MULTITAG));
      cycle(drive, vision);
      assertTrue(poseState.precise());
      assertEquals(2.5, poseState.getPose().getX(), 1e-9);
      assertEquals(3, poseState.getPose().getY(), 1e-9);
      assertEquals(30, poseState.getRotation().getDegrees(), 1e-6);
    } finally {
      SimHooks.resumeTiming();
    }
  }
}
