// 用官方仿真得到真实 SDK 的整帧，再改变单项数据核对输入边界。
// 检查曝光时刻、蓝方位姿、标签资格，以及读取队列在掉线前后的行为。
package frc.robot.subsystems.vision.limelight;

import static org.junit.jupiter.api.Assertions.*;

import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import com.limelightvision.sim.LimelightHardware;
import com.limelightvision.sim.LimelightSim;
import frc.robot.lib.vision.AprilTagFrame;
import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.lib.vision.AprilTagSolution.Status;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.subsystems.vision.VisionConfig.Backend;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.VisionIO;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.simulation.SimHooks;

class LimelightFrameAdapterTest {
  private static final Pose2d ROBOT = new Pose2d(2, 2, Rotation2d.ZERO);
  private static final Field FIELD =
      new Field(
          "training",
          "2027",
          "test",
          null,
          12,
          8,
          "FRC",
          List.of(
              new FieldTag(1, new Pose3d(4, 1.5, .5, new Rotation3d(0, 0, Math.PI))),
              new FieldTag(2, new Pose3d(4, 2.5, .5, new Rotation3d(0, 0, Math.PI)))));
  private final LimelightFrameAdapter adapter =
      new LimelightFrameAdapter(Set.of(1, 2), VisionConfig.DEFAULT_NOISE);

  @BeforeAll
  static void setup() {
    assertTrue(HAL.initialize());
  }

  private static LimelightSim simulator(Limelight camera) {
    return new LimelightSim(camera, LimelightHardware.LIMELIGHT_4)
        .withFieldMap(VisionIOLimelightSim.fieldMap(FIELD))
        .withCameraPose(new Pose3d(.25, 0, .5, Rotation3d.ZERO))
        .withPixelNoise(0)
        .withCaptureLatencyMillis(10, 10)
        .withTargetingLatencyMillis(50, 50);
  }

  private static LimelightResults sample(String name) {
    try (var camera = new Limelight(name);
        var sim = simulator(camera)) {
      sim.update(ROBOT);
      var frames = camera.readResultsQueue();
      assertEquals(1, frames.length);
      assertEquals("", frames[0].error);
      assertEquals(2, frames[0].reportedTagCount);
      return frames[0];
    }
  }

  @Test
  void readsOneBlueRobotPoseAndSubtractsLatencyOnce() {
    var result = sample("ll-two");
    result.receiveTimestampSeconds = 2;
    result.robotPoseMT1WpiBlue = new Pose3d(2, 3, 0, new Rotation3d(0, 0, Math.PI / 2));
    var frame = adapter.toFrame(result).measurement();
    assertEquals(1.94, frame.captureTime(), 1e-9);
    assertEquals(2, frame.publishTime());
    assertEquals(AprilTagFrame.UNKNOWN_SYNC_AGE, frame.timeSyncAge());
    assertEquals(2, frame.solution().x());
    assertEquals(3, frame.solution().y());
    assertEquals(Math.PI / 2, frame.solution().yaw(), 1e-9);
    assertEquals(HeadingSource.MULTI_TAG, frame.solution().headingSource());
    assertEquals(2, frame.solution().tagCount());
  }

  @Test
  void onlyFieldedTagsCountAndSingleTagRequiresValidAmbiguity() {
    var result = sample("ll-single");
    result.fiducialTargets[1].fielded = false;
    assertEquals(Status.NO_TAGS, adapter.toFrame(result).measurement().solution().status());
    result.reportedTagCount = 1;
    var single = result.fiducialTargets[0];
    for (double ambiguity : new double[] {0, .2}) {
      single.ambiguity = ambiguity;
      var pose = adapter.toFrame(result).measurement().solution();
      assertEquals(HeadingSource.SINGLE_TAG, pose.headingSource());
      assertEquals(1, pose.tagCount());
    }
    for (double ambiguity : new double[] {-1, .201, Double.NaN, Double.POSITIVE_INFINITY}) {
      single.ambiguity = ambiguity;
      assertEquals(
          Status.WEAK_SINGLE_TAG, adapter.toFrame(result).measurement().solution().status());
    }
  }

  @Test
  void missingMegaTag1PoseCannotSeedTheFieldOrigin() {
    var result = sample("ll-missing-mt1");
    result.robotPoseMT1WpiBlue = Pose3d.ZERO;
    var solution = adapter.toFrame(result).measurement().solution();
    assertEquals(Status.NO_SOLUTION, solution.status());
    assertEquals(HeadingSource.NONE, solution.headingSource());
  }

  @Test
  void incompleteOrInvalidFramesCannotProduceEvidence() {
    var result = sample("ll-invalid");
    result.fiducialTargets[1].fiducialId = result.fiducialTargets[0].fiducialId;
    assertEquals(Status.NO_TAGS, adapter.toFrame(result).measurement().solution().status());
    result.fiducialTargets[1].fiducialId = 99;
    assertEquals(Status.NO_TAGS, adapter.toFrame(result).measurement().solution().status());
    result.fiducialTargets[1].fiducialId = 3 - result.fiducialTargets[0].fiducialId;
    result.avgTagDistanceMeters = Double.NaN;
    assertEquals(Status.INVALID_DATA, adapter.toFrame(result).measurement().solution().status());
    result.avgTagDistanceMeters = 2;
    result.receiveTimestampSeconds = .04;
    assertEquals(Status.INVALID_DATA, adapter.toFrame(result).measurement().solution().status());
    result.receiveTimestampSeconds = 2;
    result.captureLatencyMillis = -1;
    assertEquals(Status.INVALID_DATA, adapter.toFrame(result).measurement().solution().status());
    var incomplete = Limelight.decode(new byte[] {(byte) 0x81}, 2_000_000_000L);
    assertFalse(incomplete.error.isEmpty());
    assertEquals(
        Status.INVALID_DATA, adapter.toFrame(incomplete).measurement().solution().status());
  }

  @Test
  void disconnectClearsTagsAndReconnectionDoesNotResendOldFrames() {
    SimHooks.pauseTiming();
    var camera = new Limelight("ll-reconnect");
    var config = new Camera("optional", Backend.LIMELIGHT, camera.getName(), Transform3d.ZERO);
    try (var io = new VisionIOLimelight(camera, config, FIELD);
        var sim = simulator(camera)) {
      var inputs = new VisionIO.VisionIOInputs();
      io.updateInputs(inputs);
      assertFalse(inputs.connected[0]);
      assertEquals(0, inputs.measurements.length);
      for (int i = 0; i < 3; i++) {
        SimHooks.stepTiming(.08);
        sim.update(ROBOT);
      }
      io.updateInputs(inputs);
      assertTrue(inputs.connected[0]);
      assertEquals(3, inputs.measurements.length);
      assertArrayEquals(new int[] {1, 2}, inputs.tagIds);
      io.updateInputs(inputs);
      assertEquals(0, inputs.measurements.length);
      assertEquals(2, inputs.tagIds.length);

      // 将一帧留在队列中直到 SDK 判定超时。只记录该帧，不能补发旧位置。
      SimHooks.stepTiming(.08);
      sim.update(ROBOT);
      sim.setConnected(false);
      SimHooks.stepTiming(.4);
      sim.update(ROBOT);
      io.updateInputs(inputs);
      assertFalse(inputs.connected[0]);
      assertEquals(0, inputs.tagIds.length);
      assertEquals(1, inputs.measurements.length);
      assertEquals(Status.NO_SOLUTION, inputs.measurements[0].solution().status());
      sim.setConnected(true);
      SimHooks.stepTiming(.1);
      sim.update(ROBOT);
      io.updateInputs(inputs);
      assertTrue(inputs.connected[0]);
      assertEquals(1, inputs.measurements.length);
      assertEquals(HeadingSource.MULTI_TAG, inputs.measurements[0].solution().headingSource());
      for (int i = 0; i < 3; i++) {
        SimHooks.stepTiming(.1);
        sim.update(new Pose2d(6, 2, Rotation2d.ZERO));
      }
      io.updateInputs(inputs);
      assertTrue(inputs.connected[0]);
      assertEquals(0, inputs.tagIds.length);
      assertEquals(Status.NO_SOLUTION, inputs.measurements[2].solution().status());
    } finally {
      SimHooks.resumeTiming();
    }
  }
}
