// 验证 PhotonVision 仿真从官方模型位姿产生标签帧和延迟观测。
// 官方 VisionSystemSim 处理曝光/延迟/投影；检查投影与解算流程。
package frc.robot.subsystems.vision.photon;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldDefinition;
import frc.robot.lib.vision.AprilTagDetectionFrame;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionRig;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;

class PhotonPhysicsSimTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  @Tag("vision")
  @Test
  void officialSystemDeliversAllThreeCamerasAfterLatency() throws Exception {
    // 官方 VisionSystemSim 按单调时钟/FPS 推进；Timer.delay 让真实时间经过延迟。
    var vision = new VisionConfig("iso5", VisionConfig.combatA().cameras());
    var field = FieldDefinition.forWorld("practice").loadField();
    var modelPose = new AtomicReference<>(new Pose2d(2.5, 3.5, Rotation2d.ZERO));

    try (var sim =
        new VisionRig(vision, field, () -> new Pose3d(modelPose.get()), t -> Optional.empty(), 5)) {
      var in = new VisionIO.VisionIOInputs();
      var frames = new ArrayList<AprilTagDetectionFrame>();

      // 推进约 0.8 秒真实时间，让官方系统曝光并交付帧。
      for (int i = 0; i < 80; i++) {
        sim.updateInputs(in);
        frames.addAll(List.of(in.measurements));
        Timer.delay(.01);
      }

      // 三台相机都应通过 NT 读取端交付帧。
      var cameras =
          frames.stream().map(AprilTagDetectionFrame::cameraIndex).distinct().sorted().toList();
      assertEquals(3, cameras.size(), "All three cameras should deliver frames");
    }
  }
}
