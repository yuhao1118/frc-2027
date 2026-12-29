// 两种官方模拟器共享场地和运动真值，测试从实际取帧、组合到位姿发布的完整路径。
// 确认单路断连、移动和倾斜和配置顺序不会污染其他相机。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import com.limelightvision.Limelight;
import frc.robot.Constants.Mode;
import frc.robot.field.FieldDefinition;
import frc.robot.lib.vision.AprilTagFrame;
import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.lib.vision.AprilTagSolution.Status;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.vision.VisionConfig.Backend;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.limelight.VisionIOLimelight;
import frc.robot.support.FakeDriveIO;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.concurrent.atomic.AtomicReference;
import limelight.LimelightCameraRig;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.photonvision.PhotonCamera;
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
import photonvision.PhotonCameraRig;

class MixedVisionTest {
  private static final Transform3d MOUNT = new Transform3d(.25, 0, .5, Rotation3d.ZERO);
  private static final Camera LEFT = new Camera("left", Backend.PHOTONVISION, "pv-left", MOUNT);
  private static final Camera RIGHT =
      new Camera("right", Backend.LIMELIGHT, "limelight-right", MOUNT);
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
  private static final Pose2d START = new Pose2d(2, 2, Rotation2d.ZERO);

  @BeforeAll
  static void setup() {
    assertTrue(HAL.initialize());
  }

  @Tag("vision")
  @Test
  void defaultsAndDuplicateDevicesAreCheckedBeforeOpeningCameras() {
    for (var config : List.of(VisionConfig.combatA(), VisionConfig.combatB())) {
      assertEquals(
          List.of("front-left", "front-right", "rear"),
          config.cameras().stream().map(Camera::name).toList());

      for (var camera : config.cameras()) {
        assertEquals(Backend.PHOTONVISION, camera.backend());
        assertEquals(camera.name(), camera.deviceName());
      }
    }

    var sameName = new Camera("left", Backend.LIMELIGHT, "limelight-alt", MOUNT);
    var sameCamera = new Camera("alias", Backend.LIMELIGHT, "limelight-right", MOUNT);

    assertThrows(
        IllegalArgumentException.class,
        () -> new VisionConfig("same-name", List.of(LEFT, sameName)));
    assertThrows(
        IllegalArgumentException.class,
        () -> new VisionConfig("same-device", List.of(RIGHT, sameCamera)));
  }

  @Tag("vision")
  @Test
  void configuredRealReadersUseLogicalNamesAndCloseWithoutHardware() {
    var other = new Camera("another", Backend.LIMELIGHT, "limelight-unplugged", MOUNT);
    var config = new VisionConfig("real-readers", List.of(RIGHT, other));

    try (var io =
        VisionAssembly.readers(
            Mode.COMBAT_A, config, FIELD, time -> Optional.empty(), new ArrayList<>())) {
      var inputs = new VisionIO.VisionIOInputs();
      io.updateInputs(inputs);

      assertArrayEquals(new String[] {"right", "another"}, inputs.cameras);
      assertArrayEquals(new boolean[] {false, false}, inputs.connected);
      assertEquals(0, inputs.measurements.length);
    }
  }

  @Tag("vision")
  @Test
  void bothSimulatorsDeliverTheCorrectRobotPoseAfterMovingTheModel() {
    var config = new VisionConfig("mixed", List.of(RIGHT, LEFT));
    var pose = new AtomicReference<>(START);

    try (var io =
        new VisionRig(config, FIELD, () -> new Pose3d(pose.get()), time -> Optional.empty(), 65)) {

      checkPlacement(io, pose.get());
      pose.set(new Pose2d(1.2, 2, Rotation2d.ZERO));

      for (int tick = 0; tick < 16; tick++) {
        io.updateInputs(new VisionIO.VisionIOInputs());
        Timer.delay(.01);
      }

      checkPlacement(io, pose.get());
    }
  }

  @Tag("vision")
  @Test
  void bothSimulatorsProjectTheSameTagFromTheTiltedBody() {
    var tag = new Pose3d(4, 2, .5, new Rotation3d(0, 0, Math.PI));
    var field =
        new Field("pitch", "2027", "test", null, 12, 8, "FRC", List.of(new FieldTag(1, tag)));

    try (var photon = new PhotonCamera("sim-pitch-left");
        var device = new Limelight("sim-pitch-right");
        var photons = new PhotonCameraRig(field);
        var lights = new LimelightCameraRig(field)) {
      photons.add(photon, MOUNT, VisionRig.properties(), 78, false, 6, t -> false, q -> {});
      lights.add(device, MOUNT, 79);
      var raised = new Pose3d(2, 2, .11, new Rotation3d(0, Math.toRadians(-8), 0));

      for (var robot : List.of(new Pose3d(START), raised)) {

        var relative = tag.relativeTo(robot.plus(MOUNT));
        double projection = Math.toDegrees(Math.atan2(relative.getZ(), relative.getX()));
        double photonPitch = Double.NaN;
        double photonMs = -1;

        for (int i = 0; i < 60; i++) {
          photons.update(robot);
          lights.update(robot);

          for (var frame : photon.getAllUnreadResults()) {
            if (frame.hasTargets()) {
              photonPitch = frame.getBestTarget().getPitch();
              photonMs =
                  (frame.metadata.publishTimestampNanos - frame.metadata.captureTimestampNanos)
                      / 1e6;
            }
          }

          Timer.delay(.01);
        }

        var last = device.getLatestResults();
        assertTrue(last.hasTarget());

        double lightPitch = last.fiducialTargets[0].tyDegrees;

        assertTrue(photonMs >= 0);
        assertEquals(projection, photonPitch, .5);
        assertEquals(projection, lightPitch, .5);
      }
    }
  }

  private static void checkPlacement(VisionIO io, Pose2d pose) {
    var inputs = new VisionIO.VisionIOInputs();
    var solved = new HashSet<String>();
    var detected = new HashSet<String>();

    for (int tick = 0; tick < 55; tick++) {
      io.updateInputs(inputs);
      assertEquals(inputs.measurements.length, inputs.methods.length);

      for (int i = 0; i < inputs.measurements.length; i++) {
        var frame = inputs.measurements[i];
        String name = inputs.cameras[frame.cameraIndex()];

        assertEquals(name.equals("right"), inputs.methods[i].equals("MEGATAG1"));

        if (frame.solution().status() != Status.SOLVED) {
          continue;
        }

        assertTrue(frame.captureTime() <= frame.publishTime());
        assertTrue(
            frame.solution().pose().getTranslation().getDistance(pose.getTranslation()) < .25,
            name + " " + frame);

        if (frame.solution().headingSource() == HeadingSource.MULTI_TAG) {
          solved.add(name);
        }
      }

      for (int i = 0; i < inputs.tagIds.length; i++) {
        assertTrue(Set.of(1, 2).contains(inputs.tagIds[i]));

        detected.add(inputs.cameras[inputs.tagCameraIndices[i]]);
      }

      Timer.delay(.01);
    }

    assertEquals(Set.of("left", "right"), solved);
    assertEquals(solved, detected);
  }

  @Test
  void cameraWithoutDataDoesNotClearAnotherCamerasTags() {
    var config = new VisionConfig("live-source", List.of(LEFT));

    try (var group =
        new VisionIOGroup(
            List.of(
                new VisionIOLimelight(RIGHT, FIELD),
                new VisionRig(
                    config, FIELD, () -> new Pose3d(START), time -> Optional.empty(), 17)))) {
      var inputs = new VisionIO.VisionIOInputs();

      for (int tick = 0; tick < 35; tick++) {
        group.updateInputs(inputs);
        Timer.delay(.01);
      }

      assertArrayEquals(new String[] {"right", "left"}, inputs.cameras);
      assertFalse(inputs.connected[0]);
      assertArrayEquals(new int[] {1, 2}, inputs.tagIds);
      assertArrayEquals(new int[] {1, 1}, inputs.tagCameraIndices);
    }
  }

  @Test
  void oneLimelightCanConfirmWhileEnabledWithOnlyOneClearTag() {
    // 近处斜看一张标签，官方模拟器能从透视差区分两个朝向。
    var tag = new FieldTag(1, new Pose3d(3.45, 2, .5, new Rotation3d(0, 0, Math.toRadians(150))));
    var field = new Field("training", "2027", "single", null, 12, 8, "FRC", List.of(tag));

    checkEnabledStart("ll-one-tag", field, .80);
  }

  @Test
  void oneLimelightCanConfirmWhileEnabledWithTwoTags() {
    checkEnabledStart("ll-two-tags", FIELD, .30);
  }

  private static void checkEnabledStart(String name, Field field, double minimumSeconds) {
    var state = new PoseState(Timer::getTimestamp);
    var config = new VisionConfig(name, List.of(RIGHT));
    var io = new FakeDriveIO();

    SimHooks.pauseTiming();

    try (var drive = new Drive(io, DriveConfig.combatA(), () -> false, Timer::getTimestamp, state);
        var vision =
            new Vision(
                new VisionRig(config, field, () -> new Pose3d(START), drive::sampleHeading, 27),
                field,
                drive)) {
      double start = Timer.getTimestamp();

      for (int tick = 0; tick < 300 && !state.precise(); tick++) {
        SimHooks.stepTiming(.01);
        drive.readInputs();
        vision.updateInputs();
        drive.publishState();
      }

      double elapsed = Timer.getTimestamp() - start;

      assertTrue(state.precise(), name + " " + state.getPose());
      assertTrue(elapsed >= minimumSeconds, name + " " + elapsed);
      assertTrue(state.getPose().getTranslation().getDistance(START.getTranslation()) < .05);
      assertEquals(Pose2d.ZERO, io.pose);
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void singleAndMixedOfficialSourcesReachDriveThroughTheSameVisionEntry() {
    checkFusion(new VisionConfig("only-ll", List.of(RIGHT)));
    checkFusion(new VisionConfig("mixed-drive", List.of(LEFT, RIGHT)));
  }

  private static void checkFusion(VisionConfig config) {
    var state = new PoseState(Timer::getTimestamp);

    try (var drive =
            new Drive(
                new FakeDriveIO(), DriveConfig.combatA(), () -> true, Timer::getTimestamp, state);
        var vision =
            new Vision(
                new VisionRig(config, FIELD, () -> new Pose3d(START), drive::sampleHeading, 27),
                FIELD,
                drive)) {
      for (int i = 0; i < 45; i++) {
        drive.readInputs();
        vision.updateInputs();
        drive.publishState();
        Timer.delay(.01);
      }

      assertTrue(state.precise(), config.id());
      assertTrue(state.getPose().getTranslation().getDistance(START.getTranslation()) < .12);
    }
  }

  @Tag("vision")
  @ParameterizedTest
  @CsvSource({
    "PHOTONVISION,LIMELIGHT",
    "LIMELIGHT,PHOTONVISION",
    "PHOTONVISION,PHOTONVISION",
    "LIMELIGHT,LIMELIGHT"
  })
  void reefscape(Backend left, Backend right) {
    var field = FieldDefinition.forWorld("2025").loadField();
    var config = VisionConfig.subzero2025();
    var cameras = new ArrayList<Camera>();
    double[] xs = {-.012552, -.012552, -.081165, -.081165};
    double[] ys = {.319809, -.319809, .322330, -.322330};
    double[] yaw = {70, -70, 125, -125};
    for (int i = 0; i < 4; i++) {
      var camera = config.cameras().get(i);
      var expected =
          new Transform3d(
              xs[i],
              ys[i],
              .191168,
              new Rotation3d(0, Math.toRadians(-20), Math.toRadians(yaw[i])));
      assertEquals(expected, camera.robotToCamera());
      var backend = left;
      if (ys[i] < 0) {
        backend = right;
      }
      cameras.add(
          new Camera(camera.name(), backend, camera.deviceName(), expected, camera.noise()));
    }
    var driveIO = new FakeDriveIO();
    var truth = new AtomicReference<>(START);
    var state = new PoseState(Timer::getTimestamp);
    var error = new ArrayList<Double>();
    var yawError = new ArrayList<Double>();
    var age =
        List.of(
            new ArrayList<Double>(),
            new ArrayList<Double>(),
            new ArrayList<Double>(),
            new ArrayList<Double>());
    int confirm = -1, restored = -1;
    SimHooks.pauseTiming();
    try (var drive =
            new Drive(driveIO, DriveConfig.combatA(), () -> true, Timer::getTimestamp, state);
        var rig =
            new VisionRig(
                new VisionConfig("four-" + left + "-" + right, cameras),
                field,
                () -> new Pose3d(truth.get()),
                drive::sampleHeading,
                6766)) {
      // 在原始 IO 边界切断左侧的交付。右侧两路仍由完整厂商读端产生。
      class Link implements VisionIO {
        boolean offline;
        VisionIOInputs latest;

        @Override
        public void updateInputs(VisionIOInputs inputs) {
          rig.updateInputs(inputs);
          if (offline) {
            inputs.connected[0] = false;
            inputs.connected[2] = false;
            var measurements = new ArrayList<AprilTagFrame>();
            var methods = new ArrayList<String>();
            for (int i = 0; i < inputs.measurements.length; i++) {
              var frame = inputs.measurements[i];
              if (frame.cameraIndex() % 2 == 1) {
                measurements.add(frame);
                methods.add(inputs.methods[i]);
              }
            }
            inputs.measurements = measurements.toArray(AprilTagFrame[]::new);
            inputs.methods = methods.toArray(String[]::new);
            var ids = new ArrayList<Integer>();
            var sources = new ArrayList<Integer>();
            for (int i = 0; i < inputs.tagIds.length; i++) {
              if (inputs.tagCameraIndices[i] % 2 == 0) {
                continue;
              }
              ids.add(inputs.tagIds[i]);
              sources.add(inputs.tagCameraIndices[i]);
            }
            inputs.tagIds = ids.stream().mapToInt(Integer::intValue).toArray();
            inputs.tagCameraIndices = sources.stream().mapToInt(Integer::intValue).toArray();
          }
          latest = inputs;
        }
      }
      var link = new Link();
      try (var vision = new Vision(link, field, drive)) {
        int surviving = 0;
        double reconnectedAt = Double.POSITIVE_INFINITY;
        for (int i = 0; i < 880; i++) {
          SimHooks.stepTiming(.01);
          driveIO.distanceMeters = Math.clamp((i - 120) * .020, 0, 13.4);
          var pose = new Pose2d(2 + driveIO.distanceMeters, 2, Rotation2d.ZERO);
          truth.set(pose);
          link.offline = i >= 160 && i < 260;
          if (i == 260) {
            reconnectedAt = Timer.getTimestamp();
          }
          drive.readInputs();
          vision.updateInputs();
          drive.publishState();
          if (state.precise() && confirm < 0) {
            confirm = i;
          }
          if (link.offline) {
            assertEquals(List.of("front-left", "back-left"), vision.disconnectedCameras());
            assertTrue(state.precise());
          }
          if (i >= 120) {
            error.add(state.getPose().getTranslation().getDistance(pose.getTranslation()));
            yawError.add(
                Math.abs(state.getPose().getRotation().minus(pose.getRotation()).getDegrees()));
          }
          var input = link.latest;
          for (int j = 0; j < input.measurements.length; j++) {
            var frame = input.measurements[j];
            int k = frame.cameraIndex();
            assertEquals(
                cameras.get(k).backend() == Backend.LIMELIGHT, input.methods[j].equals("MEGATAG1"));
            double now = Timer.getTimestamp();
            if (!Vision.rejection(frame, field, now).isEmpty()) {
              continue;
            }
            assertTrue(frame.publishTime() >= frame.captureTime());
            age.get(k).add((now - frame.captureTime()) * 1000);
            if (link.offline) {
              surviving++;
            }
            if (frame.captureTime() >= reconnectedAt && k % 2 == 0 && restored < 0) {
              restored = i;
            }
          }
        }
        assertTrue(vision.disconnectedCameras().isEmpty());
        assertTrue(surviving > 0, "右侧没有继续交付");
      }
      System.out.printf(
          "四机对照 %s / %s，确认 %.2f s，恢复后左侧首次新曝光交付 %.2f s，平移 %s m，航向 %s 度%n",
          left, right, confirm * .01, (restored - 260) * .01, range(error), range(yawError));
      for (int i = 0; i < 4; i++) {
        System.out.printf(
            "%s 有效 %d，年龄 %s ms%n", cameras.get(i).name(), age.get(i).size(), range(age.get(i)));
      }
      assertTrue(confirm >= 0 && confirm < 120);
      assertTrue(restored >= 260);
      assertTrue(state.precise());
      assertTrue(state.getPose().getTranslation().getDistance(truth.get().getTranslation()) < .15);
    } finally {
      SimHooks.resumeTiming();
    }
  }

  private static String range(List<Double> data) {
    assertFalse(data.isEmpty());
    var sorted = data.stream().mapToDouble(Double::doubleValue).sorted().toArray();
    return String.format(
        "%.4f / %.4f", sorted[sorted.length / 2], sorted[(int) Math.ceil(.95 * sorted.length) - 1]);
  }
}
