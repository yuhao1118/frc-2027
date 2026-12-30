// 用官方仿真得到真实 SDK 的整帧，再改变单项数据核对输入边界。
// 检查曝光时刻、中心位姿、标签资格，以及读取队列在掉线前后的行为。
package frc.robot.subsystems.vision.limelight;

import static org.junit.jupiter.api.Assertions.*;

import com.limelightvision.PipelineConfiguration;
import com.limelightvision.sim.LimelightHardware;
import com.limelightvision.sim.LimelightSim;
import frc.robot.lib.vision.AprilTagDetectionFrame;
import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.lib.vision.AprilTagSolution.Status;
import frc.robot.robotstate.ObstacleState;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConfig.Backend;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIO.CameraFrame;
import frc.robot.subsystems.vision.VisionIOInputsAutoLogged;
import frc.robot.support.FakeDriveIO;
import java.util.List;
import limelight.LimelightCameraRig;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.drivers.vision.limelight.Limelight;
import org.wpilib.drivers.vision.limelight.LimelightResults;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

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
  private static final Camera CAMERA =
      new Camera(
          "front", Backend.LIMELIGHT, "ll-test", new Transform3d(.25, 0, .5, Rotation3d.ZERO));

  private final LimelightFrameAdapter adapter = new LimelightFrameAdapter(CAMERA, FIELD);

  @BeforeAll
  static void setup() {
    assertTrue(HAL.initialize());
  }

  private static LimelightSim simulator(Limelight camera) {
    return new LimelightSim(camera.getName(), LimelightHardware.LIMELIGHT_4)
        .withOrigin(LimelightSim.Origin.CENTERED)
        .withFieldMap(LimelightCameraRig.fieldMap(FIELD))
        .withCameraPose(Pose3d.ZERO.transformBy(CAMERA.robotToCamera()))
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
  void readsOneCenteredRobotPoseAndSubtractsLatencyOnce() {
    var result = sample("ll-two");
    result.receiveTimestampSeconds = 2;
    result.robotPoseMT1 = new Pose3d(2, 3, 0, new Rotation3d(0, 0, Math.PI / 2));
    var frame = adapter.toFrame(result).measurement();

    assertEquals(1.94, frame.captureTime(), 1e-9);
    assertEquals(2, frame.publishTime());
    assertEquals(AprilTagDetectionFrame.UNKNOWN_SYNC_AGE, frame.timeSyncAge());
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

  private static LimelightResults singleTag(String name) {
    var pipeline =
        PipelineConfiguration.fromString(
            """
            {"pipeline_type":"pipe_fiducial","fiducial_idfilters":[1],"send_corners":1}
            """);

    try (var camera = new Limelight(name);
        var sim = simulator(camera).withPipeline(0, pipeline)) {
      sim.update(ROBOT);
      var result = camera.readResultsQueue()[0];

      assertEquals(1, result.reportedTagCount);
      assertEquals(1, result.fiducialTargets.length);
      assertEquals(4, result.fiducialTargets[0].corners.length);

      return result;
    }
  }

  @Test
  void qualifiedMegaTag1PreservesTheCenteredPoseAndItsEvidenceInReplay() {
    var result = singleTag("ll-qualified");
    var frame = adapter.toFrame(result);

    assertEquals(
        HeadingSource.QUALIFIED_SINGLE_TAG, frame.measurement().solution().headingSource());
    assertEquals(result.robotPoseMT1.toPose2d(), frame.measurement().solution().pose());

    var inputs = new VisionIOInputsAutoLogged();
    inputs.setCamera(CAMERA.name(), true, new int[] {1}, 0, new CameraFrame[] {frame});
    var table = new LogTable(0);
    inputs.toLog(table);
    var restored = new VisionIOInputsAutoLogged();
    restored.fromLog(table);

    assertEquals(frame.measurement(), restored.measurements[0]);
    assertEquals("MEGATAG1", restored.methods[0]);
  }

  @Test
  void leavingCornerOutputOffStillCorrectsPoseWithoutGrantingPermission() {
    var pipeline =
        PipelineConfiguration.fromString(
            """
            {"pipeline_type":"pipe_fiducial","fiducial_idfilters":[1]}
            """);
    var camera = new Limelight(CAMERA.deviceName());
    var state = new PoseState(Timer::getTimestamp);

    SimHooks.pauseTiming();

    try (var sim = simulator(camera).withPipeline(0, pipeline);
        var drive =
            new Drive(
                new FakeDriveIO(), DriveConfig.combatA(), () -> false, Timer::getTimestamp, state);
        var vision =
            new Vision(
                new VisionIOLimelight(camera, CAMERA, FIELD),
                FIELD,
                drive,
                state,
                new ObstacleState())) {
      var pose = new Pose2d(2, 2, Rotation2d.fromDegrees(8));

      for (int tick = 0; tick < 300; tick++) {
        SimHooks.stepTiming(.01);
        drive.readInputs();
        sim.update(pose);
        vision.updateInputs();

        assertFalse(state.precise());
      }

      assertTrue(state.healthy());
      assertTrue(state.getPose().getTranslation().getDistance(pose.getTranslation()) < .05);
      assertEquals(8, state.getRotation().getDegrees(), 1);
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void qualityLimitsAreInclusiveAndOnlyApplyToConfirmation() {
    var result = singleTag("ll-quality");
    var target = result.fiducialTargets[0];
    result.avgTagDistanceMeters = 2.5;
    target.targetAreaPercent = .20;
    target.ambiguity = .10;

    assertEquals(HeadingSource.QUALIFIED_SINGLE_TAG, source(result));

    target.ambiguity = .101;
    assertEquals(HeadingSource.SINGLE_TAG, source(result));

    target.ambiguity = .10;
    result.avgTagDistanceMeters = 2.501;

    assertEquals(HeadingSource.SINGLE_TAG, source(result));

    result.avgTagDistanceMeters = 2.5;

    for (double area : new double[] {.199, 101, Double.NaN, Double.POSITIVE_INFINITY}) {
      target.targetAreaPercent = area;
      assertEquals(HeadingSource.SINGLE_TAG, source(result));
    }
  }

  @Test
  void missingOrMalformedCornersCannotBorrowThePreviousFramesQuality() {
    var result = singleTag("ll-corners");
    var tag = result.fiducialTargets[0];

    assertEquals(HeadingSource.QUALIFIED_SINGLE_TAG, source(result));

    for (double[][] invalid :
        new double[][][] {
          {},
          {{0, 0}, {1, 0}, {1, 1}},
          {{0, 0}, {1, 0}, {1, 1}, {0}},
          {{0, 0}, {1, 0}, {1, 1}, {0, Double.NaN}},
          {{0, 0}, {1, 0}, {1, 1}, {1, 1}},
          {{0, 0}, {1, 1}, {1, 0}, {0, 1}},
          {{0, 0}, {1, 0}, {.5, .25}, {0, 1}}
        }) {
      tag.corners = invalid;
      assertEquals(HeadingSource.SINGLE_TAG, source(result));
    }
  }

  @Test
  void goodImageStillNeedsAPlausibleRobotPoseAndOnlyOneDetection() {
    var result = singleTag("ll-geometry");

    for (var invalid :
        List.of(
            new Pose3d(-6.05, 2, 0, Rotation3d.ZERO),
            new Pose3d(2, 2, .21, Rotation3d.ZERO),
            new Pose3d(2, 2, 0, new Rotation3d(.3, 0, 0)),
            new Pose3d(2, 2, 0, new Rotation3d(0, -.3, 0)),
            new Pose3d(2, 2, 0, new Rotation3d(0, 0, Math.PI)),
            new Pose3d(3.9, 2, 0, Rotation3d.ZERO))) {
      result.robotPoseMT1 = invalid;
      assertEquals(HeadingSource.SINGLE_TAG, source(result), invalid.toString());
    }

    var extra = sample("ll-extra");
    extra.fiducialTargets[0] = result.fiducialTargets[0];
    extra.fiducialTargets[1].fielded = false;
    extra.reportedTagCount = 1;

    assertEquals(HeadingSource.SINGLE_TAG, source(extra));
  }

  private HeadingSource source(LimelightResults result) {
    return adapter.toFrame(result).measurement().solution().headingSource();
  }

  @Test
  void fieldCenterDoesNotDependOnAlliancePoses() {
    var result = sample("ll-center");
    result.robotPoseMT1 = Pose3d.ZERO;
    assertEquals(HeadingSource.MULTI_TAG, source(result));

    result.robotPoseMT1WpiBlue = Pose3d.ZERO;
    assertEquals(HeadingSource.MULTI_TAG, source(result));

    result.robotPoseMT1WpiRed = Pose3d.ZERO;
    var solution = adapter.toFrame(result).measurement().solution();
    assertEquals(HeadingSource.MULTI_TAG, solution.headingSource());
    assertEquals(Pose2d.ZERO, solution.pose());
  }

  @Test
  void noTargetOrZeroReportedTagsMeansNoSolutionEvenWithAPose() {
    var result = sample("ll-no-target");
    result.valid = false;
    assertEquals(Status.NO_SOLUTION, adapter.toFrame(result).measurement().solution().status());

    result.valid = true;
    result.reportedTagCount = 0;
    assertEquals(Status.NO_SOLUTION, adapter.toFrame(result).measurement().solution().status());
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
