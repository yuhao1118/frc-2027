// 验证最新检测快照、相机来源偏移和新格式日志往返。
// 输入读取与解算共用真实入口；无解帧仍保留可显示的场地标签。
package frc.robot.subsystems.vision.photon;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldDefinition;
import frc.robot.lib.vision.AprilTagSolution.Status;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.subsystems.vision.VisionConfig.Backend;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.VisionConfig.Detection;
import frc.robot.subsystems.vision.VisionConfig.OnMiss;
import frc.robot.subsystems.vision.VisionConfig.Target;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOGroup;
import frc.robot.subsystems.vision.VisionIOInputsAutoLogged;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineMetadata;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.networktables.NetworkTableInstance;

class VisionTagInputsTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  // 只替换设备取帧，保持 Reader 的一次读取与真实 Solver；无需额外依赖或生产测试接口。
  private static final class CameraQueue extends PhotonCamera {
    private List<PhotonPipelineResult> unread = List.of();
    private boolean connected = true;
    private int reads;

    CameraQueue(NetworkTableInstance nt, String name) {
      super(nt, name);
    }

    @Override
    public List<PhotonPipelineResult> getAllUnreadResults() {
      reads++;
      var results = unread;
      unread = List.of();

      return results;
    }

    @Override
    public boolean isConnected() {
      return connected;
    }
  }

  private static PhotonPipelineResult detection(int... ids) {
    var corners =
        List.of(
            new TargetCorner(0, 0), new TargetCorner(1, 0),
            new TargetCorner(1, 1), new TargetCorner(0, 1));
    var targets = new ArrayList<PhotonTrackedTarget>();

    for (int id : ids) {
      targets.add(
          new PhotonTrackedTarget(
              0, 0, 1, 0, id, -1, -1f, new Transform3d(), new Transform3d(), .9, corners, corners));
    }

    return new PhotonPipelineResult(
        new PhotonPipelineMetadata(1_000_000_000, 1_060_000_000, 1, 0), targets, Optional.empty());
  }

  @Test
  void objectsHaveTheirOwnExposureLimitAndNeverBecomeTagMeasurements() {
    var field = FieldDefinition.PRACTICE.loadField();
    var config =
        new Camera(
                "objects",
                Backend.PHOTONVISION,
                "objects",
                new Transform3d(.25, 0, .5, Rotation3d.ZERO))
            .withDetection(new Detection(Target.ROBOT, OnMiss.HOLD, 0, .5, .1143, 1, 5));
    try (var nt = NetworkTableInstance.create()) {
      var tags = new CameraQueue(nt, "tag-front");
      var objects = new CameraQueue(nt, "objects");
      try (var group =
          new VisionIOGroup(
              List.of(
                  new VisionIOPhotonVision(
                      tags,
                      VisionConfig.combatA().cameras().getFirst(),
                      field,
                      t -> Optional.empty()),
                  new VisionIOPhotonVision(objects, config, field, t -> Optional.empty())))) {
        var corners = detection(1).getTargets().getFirst().getDetectedCorners();
        var target =
            new PhotonTrackedTarget(
                15, -6, 1, 0, -1, 0, .9f, Transform3d.ZERO, Transform3d.ZERO, -1, corners, corners);
        var queue = new ArrayList<PhotonPipelineResult>();
        for (int i = 0; i < 32; i++) {
          queue.add(detection(1));
        }
        queue.add(
            new PhotonPipelineResult(
                new PhotonPipelineMetadata(1_000_000_000, 1_060_000_000, 33, 0),
                List.of(target, target),
                Optional.empty()));
        objects.unread = queue;
        var inputs = new VisionIO.VisionIOInputs();
        group.updateInputs(inputs);
        assertEquals(1, objects.reads);
        assertEquals(1, tags.reads);
        assertEquals(1, inputs.droppedFrames);
        assertEquals(0, inputs.measurements.length);
        assertEquals(0, inputs.tagIds.length);
        assertEquals(33, inputs.objectDetections.length);
        assertEquals(-1, inputs.objectDetections[0].classId());
        assertEquals(1, inputs.objectDetections[31].cameraIndex());
        assertEquals(15, inputs.objectDetections[31].yawDeg());
        assertEquals(inputs.objectDetections[31], inputs.objectDetections[32]);
        group.updateInputs(inputs);
        assertEquals(0, inputs.objectDetections.length);
      }
    }
  }

  @Test
  void latestDetectionIsSortedAndRetainedEvenWhenSolveIsRejected() {
    var field = FieldDefinition.forWorld("practice").loadField();

    try (var nt = NetworkTableInstance.create()) {
      var camera = new CameraQueue(nt, "snapshot");

      try (var reader =
          new VisionIOPhotonVision(
              camera,
              VisionConfig.combatA().cameras().getFirst(),
              field,
              time -> Optional.empty())) {
        var inputs = new VisionIO.VisionIOInputs();
        reader.updateInputs(inputs);

        assertEquals(0, inputs.tagIds.length);

        camera.unread = List.of(detection(3), detection(2, 1, 2, 999));
        reader.updateInputs(inputs);

        assertEquals(2, camera.reads);
        assertArrayEquals(new int[] {1, 2}, inputs.tagIds);
        assertArrayEquals(new int[] {0, 0}, inputs.tagCameraIndices);
        assertEquals(2, inputs.measurements.length);
        assertEquals("NO_SOLUTION", inputs.methods[1]);
        assertEquals(Status.NO_SOLUTION, inputs.measurements[1].solution().status());

        reader.updateInputs(inputs);

        assertArrayEquals(new int[] {1, 2}, inputs.tagIds);
        assertEquals(0, inputs.measurements.length);

        camera.unread = List.of(detection(1), detection());
        reader.updateInputs(inputs);

        assertEquals(0, inputs.tagIds.length, "Last empty frame replaces earlier detections");

        camera.unread = List.of(detection(2));
        reader.updateInputs(inputs);

        assertArrayEquals(new int[] {2}, inputs.tagIds);

        camera.unread = List.of(detection(3));
        int previousReads = camera.reads;
        reader.updateInputs(inputs);

        assertEquals(previousReads + 1, camera.reads);
        assertEquals(1, inputs.measurements.length);
        assertArrayEquals(new int[] {3}, inputs.tagIds);

        camera.unread = List.of(detection(1));
        reader.updateInputs(inputs);

        assertArrayEquals(new int[] {1}, inputs.tagIds);

        camera.connected = false;
        reader.updateInputs(inputs);

        assertEquals(0, inputs.tagIds.length, "Disconnect clears cached detections");
        assertEquals(0, inputs.tagCameraIndices.length);
      }
    }
  }

  @Test
  void nestedGroupsOffsetEveryTagAndPreserveOtherCameraWhenOneClears() {
    var left = new VisionIOInputsAutoLogged();
    left.cameras = new String[] {"left"};
    left.connected = new boolean[] {true};
    left.tagIds = new int[] {1, 2};
    left.tagCameraIndices = new int[] {0, 0};
    var right = new VisionIOInputsAutoLogged();
    right.cameras = new String[] {"right", "rear"};
    right.connected = new boolean[] {true, true};
    right.tagIds = new int[] {2, 1};
    right.tagCameraIndices = new int[] {0, 1};

    try (var group =
        new VisionIOGroup(List.of(copied(left), new VisionIOGroup(List.of(copied(right)))))) {
      var combined = new VisionIOInputsAutoLogged();
      group.updateInputs(combined);

      assertArrayEquals(new String[] {"left", "right", "rear"}, combined.cameras);
      assertArrayEquals(new int[] {1, 2, 2, 1}, combined.tagIds);
      assertArrayEquals(new int[] {0, 0, 1, 2}, combined.tagCameraIndices);

      var table = new LogTable(100);
      combined.toLog(table);

      assertArrayEquals(combined.tagIds, table.get("TagIds", new int[0]));
      assertArrayEquals(combined.tagCameraIndices, table.get("TagCameraIndices", new int[0]));

      var restored = new VisionIOInputsAutoLogged();
      restored.fromLog(table);

      assertArrayEquals(combined.cameras, restored.cameras);
      assertArrayEquals(combined.tagIds, restored.tagIds);
      assertArrayEquals(combined.tagCameraIndices, restored.tagCameraIndices);

      left.tagIds = new int[0];
      left.tagCameraIndices = new int[0];
      group.updateInputs(combined);

      assertArrayEquals(new int[] {2, 1}, combined.tagIds);
      assertArrayEquals(new int[] {1, 2}, combined.tagCameraIndices);
    }
  }

  private static VisionIO copied(VisionIOInputsAutoLogged source) {
    return new VisionIO() {
      @Override
      public void updateInputs(VisionIOInputs inputs) {
        inputs.cameras = source.cameras;
        inputs.connected = source.connected;
        inputs.tagIds = source.tagIds;
        inputs.tagCameraIndices = source.tagCameraIndices;
      }
    };
  }
}
