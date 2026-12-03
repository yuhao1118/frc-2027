// 验证仿真视觉 IO：NT 往返单次消费、标准 Field2d 真值/估计分离、离群故障在传感器侧。
// 观测经 NT 由 VisionIOPhotonVision 读取，不直接调用 Solver 证明传输。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.simulation.PhysicsWorld;
import frc.robot.simulation.SensorFaults;
import frc.robot.subsystems.drive.DriveConfig;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;

class VisionSimTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  private static Field loadField() throws Exception {
    return Field.loadFromFile(Path.of("src/main/deploy/fields/practice.json"));
  }

  // 唯一 id 使 NT 相机名称不跨用例碰撞，避免保留值/订阅生命周期干扰。
  private static VisionConfig isolatedConfig(long seed) {
    return new VisionConfig("iso" + seed, VisionConfig.combatA().cameras());
  }

  @Test
  void ntRoundTripDeliversEachFrameOnce() throws Exception {
    // 同一帧经模拟发布后由 VisionIOPhotonVision 读取一次；再次读取（无新交付）不重复。
    var drive = DriveConfig.combatA();
    var vision = isolatedConfig(7);
    var world = new PhysicsWorld(drive, 7);
    world.place(new Pose2d(2.5, 3.5, Rotation2d.ZERO), 0);
    var field = loadField();
    var time = new AtomicReference<>(0.0);
    try (var sim =
        new VisionIOPhotonVisionSim(
            vision, field, world, time::get, t -> Optional.empty(), world::pose, 7)) {
      var in = new VisionIO.VisionIOInputs();
      // 每周期推进物理并驱动生产/读取，让曝光到期后经 NT 交付。
      int delivered = 0;
      for (int i = 1; i <= 80; i++) {
        world.step(.004);
        time.set(world.time());
        sim.updateInputs(in);
        delivered += in.frames.length;
      }
      assertTrue(delivered > 0, "Frames should arrive through NT after latency");

      // 不推进时间、无新到期帧：NT 订阅队列已被排空，再次读取不得重复。
      sim.updateInputs(in);
      assertEquals(0, in.frames.length, "Drained NT queue must not repeat frames");
    }
  }

  @Test
  void fieldMapSeparatesTruthFromEstimate() throws Exception {
    // 物理位置与相机安装位置随真值连续；只有 estimatedRobot 跟随估计改变。
    var drive = DriveConfig.combatA();
    var vision = isolatedConfig(8);
    var world = new PhysicsWorld(drive, 8);
    world.place(new Pose2d(2.5, 3.5, Rotation2d.ZERO), 0);
    var field = loadField();
    var time = new AtomicReference<>(0.0);
    var estimate = new AtomicReference<>(new Pose2d(1, 1, Rotation2d.ZERO));
    try (var sim =
        new VisionIOPhotonVisionSim(
            vision, field, world, time::get, t -> Optional.empty(), estimate::get, 8)) {
      var in = new VisionIO.VisionIOInputs();
      for (int i = 1; i <= 30; i++) {
        world.step(.004);
        time.set(world.time());
        sim.updateInputs(in);
      }
      var dbg = sim.simDebugField();
      var truth = world.pose();
      // 机器人对象显示当前真值；相机安装位置由真值加外参得到三台。
      assertEquals(truth.getX(), dbg.getRobotPose().getX(), 1e-9);
      assertEquals(truth.getY(), dbg.getRobotPose().getY(), 1e-9);
      assertEquals(3, dbg.getObject("cameras").getPoses().size());
      // 估计对象显示传入的估计；reset 估计器只改估计，不改真值与相机。
      assertEquals(1, dbg.getObject("estimatedRobot").getPose().getX(), 1e-9);
      estimate.set(new Pose2d(9, 7, Rotation2d.ZERO));
      world.step(.004);
      time.set(world.time());
      sim.updateInputs(in);
      assertEquals(9, sim.simDebugField().getObject("estimatedRobot").getPose().getX(), 1e-9);
      assertEquals(truth.getX(), sim.simDebugField().getRobotPose().getX(), 1e-9);
    }
  }

  @Test
  void outlierFaultOffsetsSensorPositionNotPhysicalTruth() throws Exception {
    // 离群故障施加在传感器生成位置：观测位姿偏离真值，PhysicsWorld 真值不变。
    var drive = DriveConfig.combatA();
    var vision = isolatedConfig(9);
    var world = new PhysicsWorld(drive, 9);
    world.place(new Pose2d(2.5, 3.5, Rotation2d.ZERO), 0);
    var nominal = SensorFaults.nominal();
    world.setFaults(
        new SensorFaults(
            nominal.wheelRadiusScale(),
            nominal.gyroNoiseRadians(),
            nominal.gyroBiasRadians(),
            nominal.supplyVolts(),
            nominal.frictionScale(),
            false,
            false,
            false,
            nominal.visionLatencySeconds(),
            0,
            1,
            1.5));
    var field = loadField();
    var time = new AtomicReference<>(0.0);
    try (var sim =
        new VisionIOPhotonVisionSim(
            vision, field, world, time::get, t -> Optional.empty(), world::pose, 9)) {
      var in = new VisionIO.VisionIOInputs();
      var frames = new ArrayList<FrameObservation>();
      for (int i = 1; i <= 60; i++) {
        world.step(.004);
        time.set(world.time());
        sim.updateInputs(in);
        frames.addAll(List.of(in.frames));
      }
      var solved = frames.stream().filter(f -> f.tagCount() > 0).toList();
      assertFalse(solved.isEmpty(), "Outlier-offset cameras should still project visible tags");
      // 故障偏移加在场地位姿 X 上，解算位姿明显偏离真值；真值始终为 (2.5, 3.5)。
      assertTrue(solved.stream().anyMatch(f -> f.x() > 2.5 + 1.0));
      assertEquals(2.5, world.pose().getX(), 1e-9);
    }
  }

  @Test
  void standardSimFieldPublishedToNetworkTables() throws Exception {
    // 标准 Field2d 经 Telemetry.log 发布到 NT，供兼容 Field2d 的仪表盘（如 AdvantageScope）查看。
    var drive = DriveConfig.combatA();
    var vision = isolatedConfig(10);
    var world = new PhysicsWorld(drive, 10);
    world.place(new Pose2d(2.5, 3.5, Rotation2d.ZERO), 0);
    var field = loadField();
    var time = new AtomicReference<>(0.0);
    try (var sim =
        new VisionIOPhotonVisionSim(
            vision, field, world, time::get, t -> Optional.empty(), world::pose, 10)) {
      var in = new VisionIO.VisionIOInputs();
      for (int i = 1; i <= 30; i++) {
        world.step(.004);
        time.set(world.time());
        sim.updateInputs(in);
      }
      boolean found = false;
      for (var t : NetworkTableInstance.getDefault().getTopics("")) {
        if (t.getName().startsWith("/VisionSystemSim-main/Sim Field/")) {
          found = true;
          break;
        }
      }
      assertTrue(found, "Sim Field objects should be published to NT");
    }
  }
}
