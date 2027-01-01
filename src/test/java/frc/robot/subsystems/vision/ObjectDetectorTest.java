// 用已知角度和曝光时的位姿检查投影，另查组内目标、时间边界和重置。
// 只交付真实 IO 同形的记录，不给检测器场地真值。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import combata.CombatASimulation;
import frc.robot.field.FieldDefinition;
import frc.robot.lib.vision.RobotDetectionFrame;
import frc.robot.robotstate.GamePieceState;
import frc.robot.robotstate.ObstacleState;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.vision.VisionAssembly.ObjectCameraInputs;
import frc.robot.subsystems.vision.VisionConfig.Target;
import frc.robot.subsystems.vision.VisionIO.VisionIOInputs;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class ObjectDetectorTest {
  private final PoseState pose = new PoseState(() -> 2);
  private final ObstacleState obstacles = new ObstacleState();
  private final VisionIOInputs inputs = new VisionIOInputs();
  private final ObjectCameraInputs camera = new ObjectCameraInputs();
  private final Field field = FieldDefinition.PRACTICE.loadField();
  private final ObjectDetector detector =
      new ObjectDetector(field, pose, camera, Target.ROBOT, obstacles::accept);
  private static final Pose2d EXPOSURE = new Pose2d(1, -1, Rotation2d.CCW_90DEG);

  @BeforeEach
  void setup() {
    camera.read(CombatASimulation.ROBOT_CAMERA);
    inputs.cameras = new String[] {"front-left", camera.name};
    inputs.connected = new boolean[] {true, true};
    publish(EXPOSURE, true);
  }

  private void publish(Pose2d historical, boolean precise) {
    var snapshot =
        new PoseState.Snapshot(
            Pose2d.ZERO,
            new ChassisVelocities(),
            2,
            true,
            precise,
            Pose2d.ZERO,
            PoseState.Quality.VISION);
    pose.accept(snapshot, time -> Optional.ofNullable(historical));
  }

  private static RobotDetectionFrame frame(double t, double yaw, double distance) {
    return new RobotDetectionFrame(
        1, 7, t, t + .06, 0, 0, .9, yaw, Math.toDegrees(Math.atan2(-.3857, distance)));
  }

  private List<Translation2d> read(double now, RobotDetectionFrame... frames) {
    inputs.robotDetections = frames;
    detector.update(inputs, now);
    return obstacles.getSnapshot().centers();
  }

  @Test
  void projectsAllBoxesAtExposureAndNeverRenewsFromEmptyOrDuplicateFrames() {
    var targets = read(1.06, frame(1, 30, 2), frame(1, -30, 2));
    double y = -.75 + Math.sqrt(3);
    assertEquals(List.of(new Translation2d(2, y), new Translation2d(0, y)), targets);
    assertEquals(targets, read(1.07, frame(1, 0, 3)));
    assertEquals(targets, read(1.08, frame(.99, 0, 3)));
    assertEquals(targets, read(1.10, new RobotDetectionFrame(1, 8, 1.04, 1.10, 0, -1, 0, 0, 0)));
    assertEquals(targets, read(1.15));
    assertTrue(read(1.151).isEmpty());
  }

  @Test
  void clearsOnDisconnectAndLossOfPoseOrHistory() {
    assertEquals(1, read(1.06, frame(1, 0, 2)).size());
    inputs.connected[1] = false;
    assertTrue(read(1.07).isEmpty());
    inputs.connected[1] = true;
    assertTrue(read(1.08, frame(1, 0, 2)).isEmpty());
    assertEquals(1, read(1.10, frame(1.04, 0, 2)).size());
    publish(null, true);
    assertTrue(read(1.12, frame(1.06, 0, 2)).isEmpty());
    publish(EXPOSURE, true);
    assertEquals(1, read(1.18, frame(1.12, 0, 2)).size());
    publish(EXPOSURE, false);
    assertTrue(read(1.19).isEmpty());
  }

  @Test
  void rejectsInvalidFramesBeforeReplacingTheLastObservation() {
    assertTrue(
        read(
                1.06,
                frame(1.07, 0, 2),
                frame(1, Double.NaN, 2),
                frame(1, 0, .5),
                frame(1, 0, 6),
                frame(1, 0, 1e9),
                new RobotDetectionFrame(1, 7, 1, 1.06, 0, 2, .9, 0, -6),
                new RobotDetectionFrame(1, 7, 1, 1.06, 0, 0, .4, 0, -6))
            .isEmpty());
    publish(new Pose2d(8, 0, Rotation2d.ZERO), true);
    assertTrue(read(1.12, frame(1.06, 0, 2)).isEmpty());
    publish(EXPOSURE, true);
    assertEquals(
        2,
        read(1.22, frame(1.14, 0, 2), frame(1.16, 10, 2), frame(1.15, 0, 2), frame(1.16, -10, 2))
            .size());
    assertEquals(1.16, obstacles.getSnapshot().captureTime());
  }

  @Test
  void separatesTwoClassZeroCamerasAndKeepsGroundFixedUntilAnEmptyExposure() {
    var fuel = new ObjectCameraInputs();
    fuel.read(CombatASimulation.FUEL_CAMERA);
    inputs.cameras = new String[] {"front-left", camera.name, fuel.name};
    inputs.connected = new boolean[] {true, true, true};
    var source =
        new GamePieceState.Source("held", () -> Pose3d.ZERO, () -> new Pose3d[] {Pose3d.ZERO});
    var pieces = new GamePieceState(pose, List.of(source));
    assertTrue(pieces.getGround().isEmpty());
    var ground = new ObjectDetector(field, pose, fuel, Target.GAME_PIECE, pieces::acceptGround);
    var ball =
        new RobotDetectionFrame(2, 7, 1, 1.06, 0, 0, .9, 0, Math.toDegrees(Math.atan2(-.245, 1)));
    inputs.robotDetections = new RobotDetectionFrame[] {frame(1, 0, 2), ball};
    detector.update(inputs, 1.06);
    ground.update(inputs, 1.06);
    pieces.update();
    assertEquals(1, obstacles.getSnapshot().centers().size());
    assertEquals(1.25, obstacles.getSnapshot().centers().getFirst().getY(), 1e-8);
    var initial = pieces.getPieces("ground");
    assertEquals(1, initial.size());
    assertSame(initial, pieces.getGround().orElseThrow().centers());
    assertEquals(.25, initial.getFirst().getY(), 1e-8);
    assertEquals(.075, initial.getFirst().getZ(), 1e-8);
    assertEquals(Pose3d.ZERO, pieces.getPieces("held").getFirst());

    pose.accept(
        new PoseState.Snapshot(
            EXPOSURE, new ChassisVelocities(), 2, true, true, EXPOSURE, PoseState.Quality.VISION),
        time -> Optional.of(EXPOSURE));
    inputs.robotDetections = new RobotDetectionFrame[0];
    detector.update(inputs, 1.09);
    ground.update(inputs, 1.09);
    pieces.update();
    assertEquals(initial, pieces.getPieces("ground"));
    assertEquals(EXPOSURE, pieces.getPieces("held").getFirst().toPose2d());

    inputs.robotDetections =
        new RobotDetectionFrame[] {new RobotDetectionFrame(2, 8, 1.04, 1.10, 0, -1, 0, 0, 0)};
    detector.update(inputs, 1.10);
    ground.update(inputs, 1.10);
    assertTrue(pieces.getGround().orElseThrow().centers().isEmpty());
    assertTrue(pieces.getPieces("ground").isEmpty());
    inputs.robotDetections = new RobotDetectionFrame[] {ball};
    detector.update(inputs, 1.11);
    ground.update(inputs, 1.11);
    assertTrue(pieces.getGround().orElseThrow().centers().isEmpty());
    assertEquals(1, obstacles.getSnapshot().centers().size());
  }
}
