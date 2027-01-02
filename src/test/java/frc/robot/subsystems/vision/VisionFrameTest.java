// 以两家相机共用的输入记录，验证筛选和 AdvantageKit 回放。
// 每次只改动待检查的时间、解算状态或几何量，不依赖设备和算法名称。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import combata.CombatASimulation;
import frc.robot.field.FieldDefinition;
import frc.robot.lib.vision.AprilTagDetectionFrame;
import frc.robot.lib.vision.AprilTagNoise;
import frc.robot.lib.vision.AprilTagSolution;
import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.lib.vision.AprilTagSolution.Status;
import frc.robot.lib.vision.ObjectDetectionFrame;
import frc.robot.subsystems.vision.VisionIO.CameraFrame;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.fields.Field;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

class VisionFrameTest {
  private final Field field = FieldDefinition.forWorld("practice").loadField();

  @BeforeAll
  static void setup() {
    assertTrue(HAL.initialize());
  }

  @Test
  void replayRestoresCameraAndFrameDataThenClearsAnEmptyBatch() {
    var noise = new AprilTagNoise(.06, .02, .13, .04);
    var solved = new AprilTagDetectionFrame(0, 7, 1, 1.06, .01, multiTag(2, 0), noise);
    var missing =
        new AprilTagDetectionFrame(
            0, 8, 1.04, 1.10, .01, AprilTagSolution.rejected(Status.NO_SOLUTION), noise);
    var frames =
        new CameraFrame[] {new CameraFrame(solved, "joint"), new CameraFrame(missing, "none")};
    var inputs = new VisionIOInputsAutoLogged();

    inputs.setCamera("front", true, new int[] {1, 2}, 3, frames);

    var object = new ObjectDetectionFrame(0, 9, 1.04, 1.10, .01, 0, .9, -18, -5);
    inputs.objectDetections = new ObjectDetectionFrame[] {object};
    var restored = new VisionIOInputsAutoLogged();
    var table = new LogTable(0);

    inputs.toLog(table);
    restored.fromLog(table);

    assertArrayEquals(new AprilTagDetectionFrame[] {solved, missing}, restored.measurements);
    assertArrayEquals(inputs.objectDetections, restored.objectDetections);
    assertArrayEquals(new String[] {"joint", "none"}, restored.methods);
    assertArrayEquals(new String[] {"front"}, restored.cameras);
    assertArrayEquals(new boolean[] {true}, restored.connected);
    assertArrayEquals(new int[] {1, 2}, restored.tagIds);
    assertArrayEquals(new int[] {0, 0}, restored.tagCameraIndices);
    assertEquals(3, restored.droppedFrames);

    // 下一周期无新帧。复用同一个读取对象时，不能再交付刚才两帧。
    inputs.setCamera("front", false, new int[0], 3, new CameraFrame[0]);
    var next = new LogTable(10_000_000);
    inputs.toLog(next);
    restored.fromLog(next);

    assertEquals(0, restored.measurements.length);
    assertEquals(0, restored.objectDetections.length);
    assertEquals(0, restored.methods.length);
    assertEquals(0, restored.tagIds.length);
    assertEquals(0, restored.tagCameraIndices.length);
    assertFalse(restored.connected[0]);
  }

  @Test
  void logsOnlyInstalledObjectCamerasWithTheirFrameIndicesAndMissPolicies() {
    var config = VisionConfig.combatA();
    var inputs = new ObjectCameraInputsAutoLogged();
    inputs.read(config);
    assertEquals(0, inputs.cameras.length);
    inputs.read(
        config
            .withCamera(CombatASimulation.FUEL_CAMERA)
            .withCamera(CombatASimulation.ROBOT_CAMERA));
    var table = new LogTable(0);
    inputs.toLog(table);
    var restored = new ObjectCameraInputsAutoLogged();
    restored.fromLog(table);
    assertArrayEquals(inputs.cameras, restored.cameras);
    assertEquals(2, restored.cameras.length);
    assertEquals(config.cameras().size(), restored.cameras[0].index());
    assertEquals(VisionConfig.OnMiss.CLEAR, restored.cameras[0].detection().onMiss());
    assertEquals(VisionConfig.OnMiss.HOLD, restored.cameras[1].detection().onMiss());
  }

  @Test
  void checksTimestampsButLeavesHistoryAvailabilityToDrive() {
    var solution = multiTag(2, 0);

    assertEquals("TimestampOutOfRange", rejectionAt(1.2, 1.26, 0, solution));
    assertEquals("TimestampOutOfRange", rejectionAt(1, .99, 0, solution));
    assertEquals("NonFinite", rejectionAt(1, 1.06, Double.NaN, solution));
    assertEquals("", rejectionAt(1, 1.06, 6, solution));
    assertEquals("", rejectionAt(.1, .16, 0, solution));
  }

  @Test
  void checksHeightFieldBoundsDistanceAndTagCount() {
    assertEquals("", rejection(multiTag(2, 0)));
    assertEquals("NonFinite", rejection(multiTag(Double.NaN, 0)));
    assertEquals("NonPlanarPose", rejection(multiTag(2, 1.5)));
    assertEquals("NonPlanarPose", rejection(multiTag(2, -.6)));
    assertEquals("OutsideField", rejection(multiTag(field.getFieldLength() + 1, 0)));

    var pose = new Pose3d(2, 3, 0, Rotation3d.ZERO);

    assertEquals(
        "NoTags", rejection(AprilTagSolution.solved(pose, 0, 2, -1, HeadingSource.MULTI_TAG)));
    assertEquals(
        "InvalidData", rejection(AprilTagSolution.solved(pose, 1, 2, -1, HeadingSource.MULTI_TAG)));
    assertEquals(
        "InvalidData", rejection(AprilTagSolution.solved(pose, 2, 0, -1, HeadingSource.MULTI_TAG)));
  }

  @Test
  void acceptedSingleTagsKeepTheirHeadingSourceAndStillNeedAPlanarPose() {
    var pose = new Pose3d(2, 3, 0, Rotation3d.ZERO);
    var single = AprilTagSolution.solved(pose, 1, 2, .1, HeadingSource.SINGLE_TAG);

    assertEquals("", rejection(single));
    assertTrue(single.independentHeading());

    // 历史航向辅助解可保留高歧义或缺失的歧义值，公共层只检查通用条件。
    for (double ambiguity : new double[] {0, .1, .9, -1}) {
      var assisted = AprilTagSolution.solved(pose, 1, 2, ambiguity, HeadingSource.ASSISTED);

      assertEquals("", rejection(assisted));
      assertFalse(assisted.independentHeading());
    }

    var high = new Pose3d(2, 3, 1.5, Rotation3d.ZERO);
    assertEquals(
        "NonPlanarPose",
        rejection(AprilTagSolution.solved(high, 1, 2, .9, HeadingSource.ASSISTED)));
  }

  private static AprilTagSolution multiTag(double x, double z) {
    return AprilTagSolution.solved(
        new Pose3d(x, 3, z, Rotation3d.ZERO), 2, 2, -1, HeadingSource.MULTI_TAG);
  }

  private String rejection(AprilTagSolution solution) {
    return rejectionAt(1, 1.06, 0, solution);
  }

  private String rejectionAt(
      double capture, double publish, double sync, AprilTagSolution solution) {
    var frame =
        new AprilTagDetectionFrame(
            0, 1, capture, publish, sync, solution, VisionConfig.DEFAULT_NOISE);
    return AprilTagDetector.rejection(frame, field, 1.1);
  }
}
