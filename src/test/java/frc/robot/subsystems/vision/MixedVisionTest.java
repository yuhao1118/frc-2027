// 两种官方模拟器共享场地和运动真值，测试从实际取帧、组合到位姿发布的完整路径。
// 确认单路断连、模型重摆和配置顺序不会污染其他相机。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import com.limelightvision.Limelight;
import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.lib.vision.AprilTagSolution.Status;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.vision.VisionConfig.Backend;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.limelight.VisionIOLimelight;
import frc.robot.subsystems.vision.limelight.VisionIOLimelightSim;
import frc.robot.subsystems.vision.photon.VisionIOPhotonVisionSim;
import frc.robot.subsystems.vision.photon.VisionIOPhotonVisionSim.CameraSim;
import frc.robot.support.FakeDriveIO;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.VisionTargetSim;
import org.photonvision.targeting.PhotonPipelineResult;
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

  @Test
  void configuredRealReadersUseLogicalNamesAndCloseWithoutHardware() {
    var other = new Camera("another", Backend.LIMELIGHT, "limelight-unplugged", MOUNT);
    var config = new VisionConfig("real-readers", List.of(RIGHT, other));
    try (var io = VisionAssembly.realIO(config, FIELD, time -> Optional.empty())) {
      var inputs = new VisionIO.VisionIOInputs();
      io.updateInputs(inputs);
      assertArrayEquals(new String[] {"right", "another"}, inputs.cameras);
      assertArrayEquals(new boolean[] {false, false}, inputs.connected);
      assertEquals(0, inputs.measurements.length);
    }
  }

  @Test
  void bothSimulatorsDeliverTheCorrectRobotPoseAfterMovingTheModel() {
    var config = new VisionConfig("mixed", List.of(RIGHT, LEFT));
    var pose = new AtomicReference<>(START);
    var placements = new AtomicInteger();
    try (var io =
        VisionAssembly.simIO(
            config,
            FIELD,
            () -> new Pose3d(pose.get()),
            placements::get,
            time -> Optional.empty(),
            65)) {
      checkPlacement(io, pose.get());
      pose.set(new Pose2d(1.2, 2, Rotation2d.ZERO));
      placements.incrementAndGet();
      checkPlacement(io, pose.get());
    }
  }

  @Test
  void bothSimulatorsProjectTheSameTagFromTheTiltedBody() {
    var tag = new Pose3d(4, 2, .5, new Rotation3d(0, 0, Math.PI));
    var field =
        new Field("pitch", "2027", "test", null, 12, 8, "FRC", List.of(new FieldTag(1, tag)));
    var pose = new AtomicReference<>(new Pose3d(START));
    var photonPitch = new AtomicReference<Double>();
    var config = new VisionConfig("pitch", List.of(LEFT));
    try (var photon =
            new VisionIOPhotonVisionSim(
                config,
                field,
                pose::get,
                () -> 0,
                t -> Optional.empty(),
                76,
                (camera, device, properties, map) ->
                    new CameraSim(
                        camera,
                        camera.robotToCamera(),
                        new PhotonCameraSim(device, properties, map) {
                          @Override
                          public PhotonPipelineResult process(
                              double latency, Pose3d cameraPose, List<VisionTargetSim> tags) {
                            var result = super.process(latency, cameraPose, tags);
                            if (result.hasTargets())
                              photonPitch.set(result.getBestTarget().getPitch());
                            return result;
                          }
                        }));
        var light = new VisionIOLimelightSim("pitch", RIGHT, field, pose::get, () -> 0, 79);
        var observer = new Limelight("sim-pitch-right")) {
      var raised = new Pose3d(2, 2, .11, new Rotation3d(0, Math.toRadians(-8), 0));
      for (var robot : List.of(new Pose3d(START), raised)) {
        pose.set(robot);
        var relative = tag.relativeTo(robot.plus(MOUNT));
        double projection = Math.toDegrees(Math.atan2(relative.getZ(), relative.getX()));
        var photonInputs = new VisionIO.VisionIOInputs();
        var lightInputs = new VisionIO.VisionIOInputs();
        double photonMs = -1;
        double lightMs = -1;
        photonPitch.set(null);
        for (int i = 0; i < 60; i++) {
          photon.updateInputs(photonInputs);
          light.updateInputs(lightInputs);
          for (var frame : photonInputs.measurements)
            photonMs = 1000 * (frame.publishTime() - frame.captureTime());
          for (var frame : lightInputs.measurements)
            lightMs = 1000 * (frame.publishTime() - frame.captureTime());
          Timer.delay(.01);
        }
        var last = observer.getLatestResults();
        assertTrue(last.hasTarget());
        double lightPitch = last.fiducialTargets[0].tyDegrees;
        assertNotNull(photonPitch.get());
        System.out.printf(
            "projection %.3f Photon %.3f Limelight %.3f latency %.2f / %.2f ms%n",
            projection, photonPitch.get(), lightPitch, photonMs, lightMs);
        assertTrue(photonMs >= 0 && lightMs >= 0);
        assertEquals(projection, photonPitch.get(), .5);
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
                VisionAssembly.simIO(
                    config,
                    FIELD,
                    () -> new Pose3d(START),
                    () -> 0,
                    time -> Optional.empty(),
                    17)))) {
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
                VisionAssembly.simIO(
                    config, field, () -> new Pose3d(START), () -> 0, drive::sampleHeading, 27),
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
      assertEquals(0, io.resets);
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
                VisionAssembly.simIO(
                    config, FIELD, () -> new Pose3d(START), () -> 0, drive::sampleHeading, 27),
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
}
