// 验证统一相机观测的质量、时间和标签数合法性筛选。
// 观测数据直接构造，独立检查输入边界拒绝原因。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldAssembly;
import frc.robot.localization.VisionObservation;
import java.util.*;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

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
  void equalTimeDifferentCamerasFuseOnceEachAndCorrelatedHeadingStaysTranslationOnly() {
    var accepted = new ArrayList<VisionObservation>();
    // cameras[0]="left"（带独立航向）、cameras[1]="right"；等时刻按 cameraIndex 排序后 left 在前。
    var frames = new FrameObservation[] {frame(1, 1, 0, false), frame(0, 1, 0, true)};
    var io =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs in) {
            in.frames = frames;
            in.cameras = new String[] {"left", "right"};
            in.connected = new boolean[] {true, true};
          }
        };
    try (var vision = new Vision(io, FieldAssembly.create(), accepted::add, () -> 1.1)) {
      vision.updateInputs();
      vision.updateInputs();
      assertEquals(2, accepted.size());
      assertEquals("left", accepted.get(0).source());
      assertTrue(accepted.get(0).hasHeading());
      assertFalse(accepted.get(1).hasHeading());
    }
  }

  @Test
  void rejectsFutureTimestampBadPoseAndAmbiguousSingleTag() {
    var field = FieldAssembly.create();
    // 时间顺序：曝光超前当前时刻即拒绝；过期帧交给定位历史范围处理，不在此设年龄上限。
    assertEquals("TimestampOutOfRange", frame(0, 1.2, 0, true).rejection(field, 1.1));
    // 合格多标签帧通过；同步年龄与照片年龄不再作为拒绝门槛。
    assertEquals("", frame(0, 1, 6, true).rejection(field, 1.1));
    assertEquals("", frame(0, 1, 0, true).rejection(field, 1.5));
    // 解算高度按 6328 经验值约束；roll/pitch 不另设倾斜门槛。
    assertEquals("NonPlanarPose", pose(2, 3, 1.5, 2, 2, .05).rejection(field, 1.1));
    assertEquals("NonPlanarPose", pose(2, 3, -.6, 2, 2, .05).rejection(field, 1.1));
    // 场地边界外扩 0.5 m。
    assertEquals(
        "OutsideField", pose(field.getFieldLength() + 1, 3, 0, 2, 2, .05).rejection(field, 1.1));
    // 单标签歧义超 0.2 拒绝；远距离不设硬上限，靠标准差降权。
    assertEquals("WeakSingleTag", pose(2, 3, 0, 1, 2, .3).rejection(field, 1.1));
    assertEquals("", pose(2, 3, 0, 1, 2, .1).rejection(field, 1.1));
  }

  @Test
  void reliableSingleTagAndHeadingAssistBypassWeakSingleTagGate() {
    var field = FieldAssembly.create();
    // 可靠完整单标签：策略本身已过歧义阈值，即便记录的歧义偏高也不被通用门槛误拒。
    assertEquals(
        "",
        singleTag(FrameObservation.SolveStrategy.SINGLE_TAG_PNP, .5, true).rejection(field, 1.1));
    // 历史航向辅助：完整 PnP 不可靠才降级，成功辅助解不被 WeakSingleTag 拒绝。
    assertEquals(
        "",
        singleTag(FrameObservation.SolveStrategy.HEADING_ASSISTED_SINGLE_TAG, .5, false)
            .rejection(field, 1.1));
    // 无效歧义（-1）保留：辅助帧缺失质量指标不变成 0，也不被歧义门槛拒绝。
    assertEquals(
        "",
        singleTag(FrameObservation.SolveStrategy.HEADING_ASSISTED_SINGLE_TAG, -1, false)
            .rejection(field, 1.1));
    // 旧日志 LOWEST_AMBIGUITY 保持旧语义：单标签歧义超 0.2 仍被拒绝。
    assertEquals(
        "WeakSingleTag",
        singleTag(FrameObservation.SolveStrategy.LOWEST_AMBIGUITY, .3, false)
            .rejection(field, 1.1));
    assertEquals(
        "",
        singleTag(FrameObservation.SolveStrategy.LOWEST_AMBIGUITY, .1, false)
            .rejection(field, 1.1));
    // 无解帧按 NoSolution 拒绝，区分于有标签但未解出的情况。
    assertEquals(
        "NoSolution",
        singleTag(FrameObservation.SolveStrategy.NO_SOLUTION, -1, false).rejection(field, 1.1));
  }

  @Test
  void constrainedFrameBypassesWeakSingleTagGate() {
    var field = FieldAssembly.create();
    // Constrained 地面约束解：independentHeading=false，即使 seed 歧义高也不被 WeakSingleTag 拒绝。
    assertEquals(
        "", singleTag(FrameObservation.SolveStrategy.CONSTRAINED, .9, false).rejection(field, 1.1));
    // 低歧义 seed 同样通过。
    assertEquals(
        "", singleTag(FrameObservation.SolveStrategy.CONSTRAINED, .1, false).rejection(field, 1.1));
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
    assertEquals("NonPlanarPose", nonPlanar.rejection(field, 1.1));
  }
}
