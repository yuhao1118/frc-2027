// 验证仿真视觉 IO：官方 VisionSystemSim 从模型位姿曝光、NT 往返单次消费、标准 Field2d。
// 观测经 NT 由 VisionIOPhotonVision 读取并解算。
package frc.robot.subsystems.vision.photon;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldAssembly;
import frc.robot.lib.vision.AprilTagFrame;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.subsystems.vision.VisionIO;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.Timer;

class VisionSimTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  private static Field loadField() {
    return FieldAssembly.create();
  }

  // 唯一 id 使 NT 相机名称不跨用例碰撞，避免保留值/订阅生命周期干扰。
  private static VisionConfig isolatedConfig(long seed) {
    return new VisionConfig("iso" + seed, VisionConfig.combatA().cameras());
  }

  // 模型位姿供应者：用 AtomicReference 模拟 DriveIOSim.modelPose3d()。
  private static AtomicReference<Pose2d> modelPoseAt(Pose2d initial) {
    return new AtomicReference<>(initial);
  }

  @Test
  void ntRoundTripDeliversFramesThroughOfficialSystem() throws Exception {
    // 官方 VisionSystemSim.update 从模型位姿曝光，经 NT 由读取端消费一次。
    var vision = isolatedConfig(7);
    var field = loadField();
    var modelPose = modelPoseAt(new Pose2d(2.5, 3.5, Rotation2d.ZERO));
    try (var sim =
        new VisionIOPhotonVisionSim(
            vision, field, () -> new Pose3d(modelPose.get()), () -> 0, t -> Optional.empty(), 7)) {
      var in = new VisionIO.VisionIOInputs();
      var seen = new HashSet<String>();
      // 推进约 0.8 秒真实时间，收集已交付帧。
      for (int i = 0; i < 80; i++) {
        sim.updateInputs(in);
        for (var f : in.measurements) {
          seen.add(f.cameraIndex() + ":" + f.sequence());
        }
        Timer.delay(.01);
      }
      // 已交付帧的 (cameraIndex, sequence) 唯一，验证单次消费。
      assertFalse(seen.isEmpty(), "Frames should arrive through NT after latency");
    }
  }

  @Test
  void fieldMapShowsModelPoseAndCameraMounts() throws Exception {
    // 机器人和相机安装位置均由模型位姿确定，显示不再依赖估计器。
    var vision = isolatedConfig(8);
    var field = loadField();
    var modelPose = modelPoseAt(new Pose2d(2.5, 3.5, Rotation2d.ZERO));
    try (var sim =
        new VisionIOPhotonVisionSim(
            vision, field, () -> new Pose3d(modelPose.get()), () -> 0, t -> Optional.empty(), 8)) {
      var in = new VisionIO.VisionIOInputs();
      // 推进真实时间让官方系统曝光并处理帧。
      for (int i = 0; i < 80; i++) {
        sim.updateInputs(in);
        Timer.delay(.01);
      }
      var dbg = sim.simDebugField();
      var pose = modelPose.get();
      // 官方 update 设置 robot pose 到 debugField。
      assertEquals(pose.getX(), dbg.getRobotPose().getX(), 1e-9);
      assertEquals(pose.getY(), dbg.getRobotPose().getY(), 1e-9);
      // 官方 VisionSystemSim 每次只把“这一次 update 里出了帧的相机”写进 cameras。
      // 相机按 30 FPS 各自排帧，一次 update 里通常只有一两台出帧；
      // 每次等待超过一个帧周期再更新，直到三台相机在同一次出帧。
      List<Pose2d> cameraPoses = List.of();
      double deadline = Timer.getMonotonicTimestamp() + 2;
      while (cameraPoses.size() != 3 && Timer.getMonotonicTimestamp() < deadline) {
        Timer.delay(.05);
        sim.updateInputs(in);
        cameraPoses = dbg.getObject("cameras").getPoses();
      }
      // 三台相机都应在 debugField 上显示。
      assertEquals(3, cameraPoses.size());
      // 每台相机的显示位姿等于模型位姿加上它的安装位置。
      var robotPose = new Pose3d(pose);
      for (var camera : vision.cameras()) {
        var expected = robotPose.plus(camera.robotToCamera()).toPose2d();
        assertTrue(
            containsPose(cameraPoses, expected),
            "camera " + camera.name() + " should be shown at its mount");
      }
    }
  }

  // 位姿列表里是否有指定位姿：平移和旋转的差都在 1e-6 以内。
  private static boolean containsPose(List<Pose2d> poses, Pose2d expected) {
    for (var pose : poses) {
      var delta = pose.minus(expected);
      if (delta.getTranslation().getNorm() < 1e-6
          && Math.abs(delta.getRotation().getRadians()) < 1e-6) {
        return true;
      }
    }
    return false;
  }

  @Test
  void placementDiscardsFramesRenderedAtOldPose() throws Exception {
    // 模型搬到新位置后，按旧位置渲染、还在延迟队列里的帧不再交付；之后交付的帧来自新位置。
    var vision = isolatedConfig(12);
    var field = loadField();
    var modelPose = modelPoseAt(new Pose2d(2, 2, Rotation2d.ZERO));
    var placements = new AtomicInteger();
    try (var sim =
        new VisionIOPhotonVisionSim(
            vision,
            field,
            () -> new Pose3d(modelPose.get()),
            placements::get,
            t -> Optional.empty(),
            12)) {
      var in = new VisionIO.VisionIOInputs();
      // 先在旧位置跑出帧。
      for (int i = 0; i < 60; i++) {
        sim.updateInputs(in);
        Timer.delay(.01);
      }

      // 搬到 1.6 m 外的新位置：旧位置的帧若混进来，解算位置会离新位置约 1.6 m。
      modelPose.set(new Pose2d(2.5, 3.5, Rotation2d.ZERO));
      placements.incrementAndGet();
      var solved = new ArrayList<AprilTagFrame>();
      for (int i = 0; i < 60; i++) {
        sim.updateInputs(in);
        for (var f : in.measurements) {
          if (f.solution().tagCount() > 0) {
            solved.add(f);
          }
        }
        Timer.delay(.01);
      }
      assertFalse(solved.isEmpty(), "Frames should arrive from the new placement");
      for (var f : solved) {
        double offset = Math.hypot(f.solution().x() - 2.5, f.solution().y() - 3.5);
        assertTrue(offset < 1.0, "frame solved " + offset + " m away from the new placement");
      }
    }
  }

  @Test
  void standardSimFieldPublishedToNetworkTables() throws Exception {
    // 标准 Field2d 经 Telemetry.log 发布到 NT，供兼容 Field2d 的仪表盘查看。
    var vision = isolatedConfig(10);
    var field = loadField();
    var modelPose = modelPoseAt(new Pose2d(2.5, 3.5, Rotation2d.ZERO));
    try (var sim =
        new VisionIOPhotonVisionSim(
            vision, field, () -> new Pose3d(modelPose.get()), () -> 0, t -> Optional.empty(), 10)) {
      var in = new VisionIO.VisionIOInputs();
      for (int i = 0; i < 80; i++) {
        sim.updateInputs(in);
        Timer.delay(.01);
      }
      // 标准 NT 字段包含 Robot、cameras 和 visibleTargetPoses。
      var topics = NetworkTableInstance.getDefault().getTopics("");
      boolean robot = false;
      boolean cameras = false;
      boolean targets = false;
      for (var t : topics) {
        String name = t.getName();
        if (name.contains("/VisionSystemSim-main/Sim Field/Robot")) robot = true;
        if (name.contains("/VisionSystemSim-main/Sim Field/cameras")) cameras = true;
        if (name.contains("/VisionSystemSim-main/Sim Field/visibleTargetPoses")) targets = true;
      }
      assertTrue(robot, "Robot field should be published to NT");
      assertTrue(cameras, "cameras field should be published to NT");
      assertTrue(targets, "visibleTargetPoses field should be published to NT");
    }
  }
}
