// 验证统一相机观测的质量、时间和标签数合法性筛选。
// 观测数据直接构造，独立检查输入边界拒绝原因。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldAssembly;
import frc.robot.lib.vision.AprilTagFrame;
import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.vision.replay.FrameObservation;
import frc.robot.subsystems.vision.replay.FrameObservation.SolveStrategy;
import frc.robot.subsystems.vision.replay.VisionLogInputs;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;

class FrameObservationTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  private static FrameObservation frame(
      int cameraIndex, double time, double sync, boolean independent) {
    return new FrameObservation(
        cameraIndex,
        1,
        time,
        time + .06,
        sync,
        2,
        3,
        0,
        0,
        0,
        0,
        2,
        2,
        .05,
        independent,
        FrameObservation.SolveStrategy.MULTITAG);
  }

  // 构造可调位姿帧：默认时间合法，单参数变化触发对应拒绝。
  private static FrameObservation pose(
      double x, double y, double z, int tagCount, double distance, double ambiguity) {
    return new FrameObservation(
        0,
        1,
        1,
        1.06,
        0,
        x,
        y,
        z,
        0,
        0,
        0,
        tagCount,
        distance,
        ambiguity,
        tagCount >= 2,
        FrameObservation.SolveStrategy.MULTITAG);
  }

  // 构造指定策略的单标签帧，验证策略相关的歧义过滤语义。
  private static FrameObservation singleTag(
      FrameObservation.SolveStrategy strategy, double ambiguity, boolean independent) {
    return new FrameObservation(
        0, 1, 1, 1.06, 0, 2, 3, 0, 0, 0, 0, 1, 2, ambiguity, independent, strategy);
  }

  @Test
  void replayPreservesOldStrategyOrdinalsAndSingleTagEvidence() {
    assertArrayEquals(
        new SolveStrategy[] {
          SolveStrategy.MULTITAG, SolveStrategy.HEADING_ASSISTED_SINGLE_TAG,
              SolveStrategy.LOWEST_AMBIGUITY,
          SolveStrategy.SINGLE_TAG_PNP, SolveStrategy.NO_SOLUTION, SolveStrategy.CONSTRAINED,
          SolveStrategy.FREE_HEADING_SINGLE_TAG, SolveStrategy.QUALIFIED_SINGLE_TAG_PNP
        },
        SolveStrategy.values());
    var original =
        new FrameObservation[] {
          singleTag(SolveStrategy.SINGLE_TAG_PNP, .05, true),
          singleTag(SolveStrategy.CONSTRAINED, .05, false),
          singleTag(SolveStrategy.FREE_HEADING_SINGLE_TAG, .05, true),
          singleTag(SolveStrategy.QUALIFIED_SINGLE_TAG_PNP, .05, true)
        };
    var table = new LogTable(0);
    table.put("Frames", original);
    assertEquals(109 * original.length, table.get("Frames").getRaw().length);
    var restored = new VisionLogInputs();
    restored.fromLog(table);
    assertArrayEquals(original, table.get("Frames", new FrameObservation[0]));
    for (int i = 0; i < original.length; i++) {
      assertEquals(original[i].toFrame(), restored.measurements[i]);
    }
    assertEquals(HeadingSource.SINGLE_TAG, restored.measurements[0].solution().headingSource());
    assertEquals(HeadingSource.ASSISTED, restored.measurements[1].solution().headingSource());
    for (int i = 2; i < 4; i++) {
      assertEquals(
          HeadingSource.QUALIFIED_SINGLE_TAG, restored.measurements[i].solution().headingSource());
    }
  }

  @Test
  void newLogPreservesObservationAndAnEmptyBatchNeverFallsBackToOldInput() {
    var inputs = new VisionLogInputs();
    inputs.measurements = new AprilTagFrame[] {frame(0, 1, 0, true).toFrame()};
    inputs.methods = new String[] {"arbitrary method"};
    var table = new LogTable(0);
    inputs.toLog(table);
    assertNull(table.get("Frames"));
    var restored = new VisionLogInputs();
    restored.fromLog(table);
    assertArrayEquals(inputs.measurements, restored.measurements);
    assertArrayEquals(inputs.methods, restored.methods);
    table.put("Frames", new FrameObservation[] {frame(1, 1, 0, true)});
    table.put("Measurements", new AprilTagFrame[0]);
    restored.fromLog(table);
    assertEquals(0, restored.measurements.length);
  }

  // 采样覆盖 1.0–1.05 s 的一个静止轮组批次。
  private static final DriveIO ODOMETRY =
      new DriveIO() {
        @Override
        public void updateInputs(DriveIOInputs inputs) {
          inputs.connected = true;
          inputs.odometryValid = true;
          inputs.sampleTimestamps = new double[] {1, 1.05};
          inputs.sampleYawRadians = new double[] {0, 0};
          inputs.sampleDistancesMeters = new double[8];
          inputs.sampleAnglesRadians = new double[8];
          inputs.sampleValid = new boolean[] {true, true};
        }
      };

  // 位姿估计的时钟固定在 1.1 的底盘，已读入上面的轮组批次并发布；位姿读取走传入的 PoseState。
  private static Drive driveWithOdometry(PoseState poseState) {
    var drive = new Drive(ODOMETRY, DriveConfig.combatA(), () -> false, () -> 1.1, poseState);
    drive.readInputs();
    drive.publishState();
    return drive;
  }

  @Test
  void equalTimeDifferentCamerasAreDeliveredOnceEach() {
    // cameras[0]="left"（多标签，带独立航向）、cameras[1]="right"（CONSTRAINED，只融合平移）。
    // 两帧曝光时刻相同；第二次读取到的全部是重复帧。
    var left =
        new FrameObservation(
            0,
            1,
            1,
            1.06,
            0,
            2,
            3,
            0,
            0,
            0,
            Math.toRadians(30),
            2,
            2,
            .05,
            true,
            FrameObservation.SolveStrategy.MULTITAG);
    var right =
        new FrameObservation(
            1,
            1,
            1,
            1.06,
            0,
            2,
            3,
            0,
            0,
            0,
            Math.toRadians(30),
            1,
            4,
            .9,
            false,
            FrameObservation.SolveStrategy.CONSTRAINED);
    var io =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs in) {
            in.measurements = new AprilTagFrame[] {right.toFrame(), left.toFrame()};
            in.cameras = new String[] {"left", "right"};
            in.connected = new boolean[] {true, true};
          }
        };

    // 参考：同一份轮组批次，left、right 的观测各直接送入底盘一次。
    // 底盘的 Alert 同名只能存活一个，参考底盘用完即关，再建实测底盘。
    Pose2d expected;
    var referenceState = new PoseState(() -> 1.1);
    try (var reference = driveWithOdometry(referenceState)) {
      reference.addVisionObservation(VisionObservation.fromFrame(left.toFrame(), "left"));
      reference.addVisionObservation(VisionObservation.fromFrame(right.toFrame(), "right"));
      reference.publishState();
      expected = referenceState.getPose();
    }

    // 实测：同一份轮组批次，两台相机的帧经 Vision 送入另一个底盘，第二次读取全是重复帧。
    var actualState = new PoseState(() -> 1.1);
    try (var actual = driveWithOdometry(actualState);
        var vision = new Vision(io, FieldAssembly.create(), actual, () -> 1.1)) {
      vision.updateInputs();
      vision.updateInputs();
      actual.publishState();
      assertEquals(expected, actualState.getPose());
    }
  }

  @Test
  void rejectsFutureTimestampBadPoseAndAmbiguousSingleTag() {
    var field = FieldAssembly.create();
    // 时间顺序：曝光超前当前时刻即拒绝；过期帧交给定位历史范围处理，不在此设年龄上限。
    assertEquals(
        "TimestampOutOfRange", Vision.rejection(frame(0, 1.2, 0, true).toFrame(), field, 1.1));
    // 合格多标签帧通过；同步年龄与照片年龄不再作为拒绝门槛。
    assertEquals("", Vision.rejection(frame(0, 1, 6, true).toFrame(), field, 1.1));
    assertEquals("", Vision.rejection(frame(0, 1, 0, true).toFrame(), field, 1.5));
    // 解算高度按 6328 经验值约束；roll/pitch 不另设倾斜门槛。
    assertEquals(
        "NonPlanarPose", Vision.rejection(pose(2, 3, 1.5, 2, 2, .05).toFrame(), field, 1.1));
    assertEquals(
        "NonPlanarPose", Vision.rejection(pose(2, 3, -.6, 2, 2, .05).toFrame(), field, 1.1));
    // 场地边界外扩 0.5 m。
    assertEquals(
        "OutsideField",
        Vision.rejection(pose(field.getFieldLength() + 1, 3, 0, 2, 2, .05).toFrame(), field, 1.1));
    // 单标签歧义超 0.2 拒绝；远距离不设硬上限，靠标准差降权。
    assertEquals("WeakSingleTag", Vision.rejection(pose(2, 3, 0, 1, 2, .3).toFrame(), field, 1.1));
    assertEquals("", Vision.rejection(pose(2, 3, 0, 1, 2, .1).toFrame(), field, 1.1));
  }

  @Test
  void reliableSingleTagAndHeadingAssistBypassWeakSingleTagGate() {
    var field = FieldAssembly.create();
    // 可靠完整单标签：策略本身已过歧义阈值，即便记录的歧义偏高也不被通用门槛误拒。
    assertEquals(
        "",
        Vision.rejection(
            singleTag(FrameObservation.SolveStrategy.SINGLE_TAG_PNP, .5, true).toFrame(),
            field,
            1.1));
    // 历史航向辅助：完整 PnP 不可靠才降级，成功辅助解不被 WeakSingleTag 拒绝。
    assertEquals(
        "",
        Vision.rejection(
            singleTag(FrameObservation.SolveStrategy.HEADING_ASSISTED_SINGLE_TAG, .5, false)
                .toFrame(),
            field,
            1.1));
    // 无效歧义（-1）保留：辅助帧缺失质量指标不变成 0，也不被歧义门槛拒绝。
    assertEquals(
        "",
        Vision.rejection(
            singleTag(FrameObservation.SolveStrategy.HEADING_ASSISTED_SINGLE_TAG, -1, false)
                .toFrame(),
            field,
            1.1));
    // 旧日志 LOWEST_AMBIGUITY 保持旧语义：单标签歧义超 0.2 仍被拒绝。
    assertEquals(
        "WeakSingleTag",
        Vision.rejection(
            singleTag(FrameObservation.SolveStrategy.LOWEST_AMBIGUITY, .3, false).toFrame(),
            field,
            1.1));
    assertEquals(
        "",
        Vision.rejection(
            singleTag(FrameObservation.SolveStrategy.LOWEST_AMBIGUITY, .1, false).toFrame(),
            field,
            1.1));
    // 无解帧按 NoSolution 拒绝，区分于有标签但未解出的情况。
    assertEquals(
        "NoSolution",
        Vision.rejection(
            singleTag(FrameObservation.SolveStrategy.NO_SOLUTION, -1, false).toFrame(),
            field,
            1.1));
  }

  @Test
  void constrainedFrameBypassesWeakSingleTagGate() {
    var field = FieldAssembly.create();
    // Constrained 地面约束解：independentHeading=false，即使 seed 歧义高也不被 WeakSingleTag 拒绝。
    assertEquals(
        "",
        Vision.rejection(
            singleTag(FrameObservation.SolveStrategy.CONSTRAINED, .9, false).toFrame(),
            field,
            1.1));
    // 低歧义 seed 同样通过。
    assertEquals(
        "",
        Vision.rejection(
            singleTag(FrameObservation.SolveStrategy.CONSTRAINED, .1, false).toFrame(),
            field,
            1.1));
    // CONSTRAINED 帧仍受有限值、时间、场地边界与高度筛选约束（构造非有限 z 触发 NonPlanarPose）。
    var nonPlanar =
        new FrameObservation(
            0,
            1,
            1,
            1.06,
            0,
            2,
            3,
            1.5,
            0,
            0,
            0,
            1,
            2,
            .9,
            false,
            FrameObservation.SolveStrategy.CONSTRAINED);
    assertEquals("NonPlanarPose", Vision.rejection(nonPlanar.toFrame(), field, 1.1));
  }
}
