// 验证视觉模块逐相机去重、质量过滤及观测交付。
// 合格帧经底盘位姿估计器的位姿与航向检查。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldDefinition;
import frc.robot.lib.vision.AprilTagDetectionFrame;
import frc.robot.lib.vision.AprilTagSolution;
import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.lib.vision.AprilTagSolution.Status;
import frc.robot.robotstate.ObstacleState;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.FakeDriveIO;
import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

class VisionTest {
  // 用结构化 AprilTagDetectionFrame 投递帧，复用真实 Vision 的过滤路径（不经 Gson）。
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
        inputs.measurements = new AprilTagDetectionFrame[0];
        return;
      }

      var heading = HeadingSource.ASSISTED;

      if (tagCount > 1) {
        heading = HeadingSource.MULTI_TAG;
      }

      var solution =
          new AprilTagSolution(
              x, 0, .3, 0, 0, Math.toRadians(30), tagCount, 2, .1, Status.SOLVED, heading);
      var frame =
          new AprilTagDetectionFrame(
              0, sequence, captureTime, captureTime, 0, solution, VisionConfig.DEFAULT_NOISE);
      inputs.methods = new String[] {"unknown-vendor-" + sequence};
      inputs.measurements = new AprilTagDetectionFrame[] {frame};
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

  // 明确按使能状态处理，避免多标签在禁用状态下直接初始化。
  private static Drive enabledDrive(PoseState state) {
    return new Drive(
        new FakeDriveIO(), DriveConfig.combatA(), () -> false, Timer::getTimestamp, state);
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
  private static AprilTagDetectionFrame frame(
      double time, int tagCount, double distance, HeadingSource source) {
    var solution =
        new AprilTagSolution(
            2.5, 3, 0, 0, 0, Math.toRadians(30), tagCount, distance, .05, Status.SOLVED, source);
    return new AprilTagDetectionFrame(
        0, 1, time, time + .01, 0, solution, VisionConfig.DEFAULT_NOISE);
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
        var vision =
            new Vision(
                camera,
                FieldDefinition.forWorld("practice").loadField(),
                drive,
                poseState,
                new ObstacleState())) {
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
      camera.frame(FieldDefinition.forWorld("practice").loadField().getFieldLength() + 1, 2);
      cycle(drive, vision);

      assertEquals(fused, poseState.getPose().getX(), 1e-9);
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void constrainedFrameFusesTranslationOnly() {
    singleTagBeforeMultiTag(HeadingSource.ASSISTED);
  }

  @Test
  void singleTagHeadingCannotClaimTheFirstMultiTagSeed() {
    singleTagBeforeMultiTag(HeadingSource.SINGLE_TAG);
  }

  private static VisionIO queuedCameras(
      ArrayDeque<AprilTagDetectionFrame> frames, String... cameras) {
    return new VisionIO() {
      @Override
      public void updateInputs(VisionIOInputs inputs) {
        inputs.cameras = cameras;
        inputs.connected = new boolean[cameras.length];
        Arrays.fill(inputs.connected, true);
        inputs.measurements = frames.toArray(AprilTagDetectionFrame[]::new);
        frames.clear();
      }
    };
  }

  @Test
  void equalTimeDifferentCamerasAreDeliveredOnceEach() {
    SimHooks.pauseTiming();

    try {
      double time = Timer.getTimestamp();
      var left = frame(time, 2, 2, HeadingSource.MULTI_TAG);
      var right = frame(time, 1, 4, HeadingSource.ASSISTED).withCameraIndex(1);

      // 两台相机各直接送入底盘一次，作为下方重复读取的对照。
      Pose2d expected;
      var referenceState = new PoseState(Timer::getTimestamp);

      try (var reference = enabledDrive(referenceState)) {
        reference.readInputs();
        reference.addVisionObservation(
            List.of(
                VisionObservation.fromFrame(left, "left"),
                VisionObservation.fromFrame(right, "right")));
        reference.publishState();
        expected = referenceState.getPose();

        assertTrue(expected.getX() > 0);
      }

      var frames = new ArrayDeque<AprilTagDetectionFrame>();
      var io = queuedCameras(frames, "left", "right");
      var state = new PoseState(Timer::getTimestamp);

      try (var drive = enabledDrive(state);
          var vision =
              new Vision(
                  io,
                  FieldDefinition.forWorld("practice").loadField(),
                  drive,
                  state,
                  new ObstacleState())) {
        drive.readInputs();

        for (int read = 0; read < 2; read++) {
          frames.add(right);
          frames.add(left);
          vision.updateInputs();

          assertEquals(expected, state.getPose());
        }
      }
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void sortingUsesExposureRatherThanArrivalAndDiagnosticsNeverChangeTheDecision() {
    beginDisabled();

    try {
      for (var method : new String[] {"custom", "MULTITAG", "CONSTRAINED"}) {
        var state = new PoseState(Timer::getTimestamp);
        var frames = new ArrayDeque<AprilTagDetectionFrame>();
        var io = queuedCameras(frames, "a", "b");

        try (var drive = drive(state);
            var vision =
                new Vision(
                    new VisionIO() {
                      @Override
                      public void updateInputs(VisionIOInputs inputs) {
                        io.updateInputs(inputs);
                        inputs.methods = new String[inputs.measurements.length];
                        Arrays.fill(inputs.methods, method);
                      }
                    },
                    FieldDefinition.forWorld("practice").loadField(),
                    drive,
                    state,
                    new ObstacleState())) {
          drive.readInputs();
          advance(drive);
          double now = Timer.getTimestamp();

          // 晚拍的第二台相机先到，若按到达次序播种会错误地把原点当成初始位姿。
          var earlier = frame(now - .05, 2, 1, HeadingSource.MULTI_TAG);
          var later = stationaryFrame(1, 2, HeadingSource.MULTI_TAG, 0);

          frames.add(later);
          frames.add(earlier);
          cycle(drive, vision);

          assertTrue(state.precise());
          assertTrue(state.getPose().getX() > 1, method);
        }
      }
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void conflictAtFifthExposureBlocksBothCameraOrders() {
    assertFalse(preciseAfterFiveExposures(0, HeadingSource.MULTI_TAG, .30));
    assertFalse(preciseAfterFiveExposures(1, HeadingSource.MULTI_TAG, .30));
  }

  @Test
  void simultaneousSingleAndMultiTagCountAsMultiInBothOrders() {
    assertTrue(preciseAfterFiveExposures(0, HeadingSource.QUALIFIED_SINGLE_TAG, 0));
    assertTrue(preciseAfterFiveExposures(1, HeadingSource.QUALIFIED_SINGLE_TAG, 0));
  }

  // 使能后静止在原点。前相机始终多标签，后相机可在第 5 次曝光发生偏差。
  private boolean preciseAfterFiveExposures(
      int frontIndex, HeadingSource rearSolve, double finalRearX) {
    SimHooks.pauseTiming();
    var names = new String[2];
    names[frontIndex] = "front";
    names[1 - frontIndex] = "rear";
    var frames = new ArrayDeque<AprilTagDetectionFrame>();
    var state = new PoseState(Timer::getTimestamp);

    try (var drive = enabledDrive(state);
        var vision =
            new Vision(
                queuedCameras(frames, names),
                FieldDefinition.forWorld("practice").loadField(),
                drive,
                state,
                new ObstacleState())) {
      for (int exposure = 1; exposure <= 5; exposure++) {
        SimHooks.stepTiming(.08);
        double rearX = exposure == 5 ? finalRearX : 0;
        frames.add(stationaryFrame(frontIndex, exposure, HeadingSource.MULTI_TAG, 0));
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

  private static AprilTagDetectionFrame stationaryFrame(
      int camera, int sequence, HeadingSource strategy, double x) {
    double time = Timer.getTimestamp();
    int tags = strategy == HeadingSource.MULTI_TAG ? 2 : 1;
    return new AprilTagDetectionFrame(
        camera,
        sequence,
        time,
        time,
        0,
        new AprilTagSolution(x, 0, 0, 0, 0, Math.PI, tags, 1.5, .05, Status.SOLVED, strategy),
        VisionConfig.DEFAULT_NOISE);
  }

  @Test
  void onlyQualifiedIndependentSingleTagsCanEstablishReference() {
    verifySingleTagSequence(HeadingSource.QUALIFIED_SINGLE_TAG, true, true);
    verifySingleTagSequence(HeadingSource.SINGLE_TAG, true, false);
    verifySingleTagSequence(HeadingSource.ASSISTED, false, false);
  }

  private void verifySingleTagSequence(
      HeadingSource strategy, boolean independent, boolean qualifies) {
    beginDisabled();
    var frames = new ArrayDeque<AprilTagDetectionFrame>();
    var poseState = new PoseState(Timer::getTimestamp);

    try (var drive = drive(poseState);
        var vision =
            new Vision(
                queuedCameras(frames, "test"),
                FieldDefinition.forWorld("practice").loadField(),
                drive,
                poseState,
                new ObstacleState())) {
      for (int i = 0; i < 150; i++) {
        SimHooks.stepTiming(.04);
        frames.add(frame(Timer.getTimestamp(), 1, 1, strategy));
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
        assertEquals(180, Math.abs(poseState.getRotation().getDegrees()), .01);
      }
    } finally {
      SimHooks.resumeTiming();
    }
  }

  private void singleTagBeforeMultiTag(HeadingSource first) {
    beginDisabled();
    var frames = new ArrayDeque<AprilTagDetectionFrame>();
    var io = queuedCameras(frames, "test");
    boolean independentHeading = first == HeadingSource.SINGLE_TAG;
    var poseState = new PoseState(Timer::getTimestamp);

    try (var drive = drive(poseState);
        var vision =
            new Vision(
                io,
                FieldDefinition.forWorld("practice").loadField(),
                drive,
                poseState,
                new ObstacleState())) {
      frames.add(frame(Timer.getTimestamp(), 1, 2, first));
      cycle(drive, vision);

      assertTrue(poseState.getPose().getX() > .1);

      if (independentHeading) {
        // 从 180° 朝 30° 沿短弧修正，跨到 −179° 代表反向转动。
        double correction = poseState.getRotation().minus(Rotation2d.PI).getDegrees();
        assertTrue(correction >= -150 && correction < -.01, "单标签修正角 " + correction);
      } else {
        assertEquals(180, Math.abs(poseState.getRotation().getDegrees()), 1e-3);
      }

      assertTrue(poseState.healthy());
      assertFalse(poseState.precise());

      // 同一静止位置，40 ms 后的多标签仍应建立完整场地基准。
      SimHooks.stepTiming(.04);
      frames.add(frame(Timer.getTimestamp(), 2, 2, HeadingSource.MULTI_TAG));
      cycle(drive, vision);

      assertTrue(poseState.precise());
      assertEquals(2.5, poseState.getPose().getX(), 1e-9);
      assertEquals(3, poseState.getPose().getY(), 1e-9);
      assertEquals(30, poseState.getRotation().getDegrees(), 1e-6);

      // 已经确认后只剩单标签，里程计仍健康，原有许可继续生效。
      SimHooks.stepTiming(.04);
      frames.add(frame(Timer.getTimestamp(), 1, 2, first));
      cycle(drive, vision);

      assertTrue(poseState.precise());
    } finally {
      SimHooks.resumeTiming();
    }
  }
}
