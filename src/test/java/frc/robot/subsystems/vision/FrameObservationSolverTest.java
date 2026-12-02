// 验证共用 Solver 的质量优先选择：多标签 → 可靠完整单标签 → 历史航向辅助 → 无解。
// 用构造的 PhotonPipelineResult 直接驱动 Solver，独立检查策略与航向语义。
package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.vision.VisionConfig.Camera;
import java.nio.file.Path;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.photonvision.targeting.PhotonPipelineMetadata;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;
import org.wpilib.fields.Field;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

class FrameObservationSolverTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  private static final List<TargetCorner> CORNERS =
      List.of(
          new TargetCorner(0, 0),
          new TargetCorner(1, 0),
          new TargetCorner(1, 1),
          new TargetCorner(0, 1));

  private static Field loadField() throws Exception {
    return Field.loadFromFile(Path.of("src/main/deploy/fields/practice.json"));
  }

  // 构造单标签：给定 ID、歧义与相机到标签的变换；yaw/pitch 为 0，距离取变换平移长度。
  private static PhotonTrackedTarget target(int id, double ambiguity, Transform3d cameraToTarget) {
    return new PhotonTrackedTarget(
        0, 0, 1, 0, id, -1, -1f, cameraToTarget, cameraToTarget, ambiguity, CORNERS, CORNERS);
  }

  private static PhotonPipelineResult result(double time, PhotonTrackedTarget... targets) {
    long nanos = Math.round(time * 1e9);
    return new PhotonPipelineResult(
        new PhotonPipelineMetadata(nanos, nanos, 1, 0), List.of(targets), Optional.empty());
  }

  @Test
  void reliableSingleTagUsedBeforeHeadingAssist() throws Exception {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    // 历史航向与视觉解不同：可靠单标签仍用完整视觉位姿，不进入辅助分支。
    var heading = new AtomicReference<>(new Rotation2d(1.0));
    var solver = new FrameObservation.Solver(camera, field, t -> Optional.of(heading.get()));
    var frame =
        solver.solve(
            result(
                1.0,
                target(1, .05, new Transform3d(new Translation3d(2, 0, 0), new Rotation3d()))));
    assertEquals(FrameObservation.SolveStrategy.SINGLE_TAG_PNP, frame.solve());
    assertTrue(frame.independentHeading());
    assertEquals(1, frame.tagCount());
    assertEquals(.05, frame.ambiguity(), 1e-9);
  }

  @Test
  void highAmbiguityFallsBackToHeadingAssistOnlyWithHistory() throws Exception {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());

    // 有曝光历史航向：完整 PnP 不可靠，降级到辅助，仅融合平移。
    var withHistory =
        new FrameObservation.Solver(camera, field, t -> Optional.of(new Rotation2d(.2)));
    var assisted = withHistory.solve(result(1.0, target(1, .5, trf)));
    assertEquals(FrameObservation.SolveStrategy.HEADING_ASSISTED_SINGLE_TAG, assisted.solve());
    assertFalse(assisted.independentHeading());

    // 无历史航向：不兜底接受弱 PnP，也不产生仅含历史航向的视觉帧。
    var noHistory = new FrameObservation.Solver(camera, field, t -> Optional.empty());
    var none = noHistory.solve(result(1.0, target(1, .5, trf)));
    assertEquals(FrameObservation.SolveStrategy.NO_SOLUTION, none.solve());
    assertEquals(0, none.tagCount());
  }

  @Test
  void invalidAmbiguityIsNotTreatedAsReliable() throws Exception {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());

    // ambiguity=-1 不通过 Math.max(0,·) 变成可靠；无历史时无解。
    var noHistory = new FrameObservation.Solver(camera, field, t -> Optional.empty());
    assertEquals(
        FrameObservation.SolveStrategy.NO_SOLUTION,
        noHistory.solve(result(1.0, target(1, -1, trf))).solve());

    // 几何数据可用 + 历史航向可用时仍允许辅助（缺失质量指标不阻止辅助）。
    var withHistory =
        new FrameObservation.Solver(camera, field, t -> Optional.of(new Rotation2d(.1)));
    var assisted = withHistory.solve(result(1.0, target(1, -1, trf)));
    assertEquals(FrameObservation.SolveStrategy.HEADING_ASSISTED_SINGLE_TAG, assisted.solve());
    assertFalse(assisted.independentHeading());
  }

  @Test
  void picksLowestAmbiguityReliableTagAndBreaksTiesByTagId() throws Exception {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    // 无历史，迫使走可靠单标签分支；两个标签歧义不同，选较低者。
    var solver = new FrameObservation.Solver(camera, field, t -> Optional.empty());
    var lower =
        solver.solve(
            result(
                1.0,
                target(1, .1, new Transform3d(new Translation3d(2, 0, 0), new Rotation3d())),
                target(2, .05, new Transform3d(new Translation3d(2, 0, 0), new Rotation3d()))));
    assertEquals(FrameObservation.SolveStrategy.SINGLE_TAG_PNP, lower.solve());
    // 记录的歧义对应被选中的标签 2（0.05），不是列表首项标签 1。
    assertEquals(.05, lower.ambiguity(), 1e-9);

    // 并列歧义按标签 ID 升序：标签 1 与 2 同为 0.05，选标签 1。两标签场地位姿 Y 不同（1.5 vs 3.0），
    // 解算位姿的 Y 区分被选标签。
    var tied =
        solver.solve(
            result(
                1.0,
                target(2, .05, new Transform3d(new Translation3d(2, 0, 0), new Rotation3d())),
                target(1, .05, new Transform3d(new Translation3d(2, 0, 0), new Rotation3d()))));
    assertEquals(FrameObservation.SolveStrategy.SINGLE_TAG_PNP, tied.solve());
    assertEquals(.05, tied.ambiguity(), 1e-9);
    // 标签 1 在 Y=1.5，标签 2 在 Y=3.0；相机到标签变换相同，解算 Y 接近标签 1 的 1.5。
    assertTrue(Math.abs(tied.y() - 1.5) < Math.abs(tied.y() - 3.0));
  }

  @Test
  void headingAssistUsesExposureTimeHeadingNotCurrent() throws Exception {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());
    // 曝光时刻 t=1.0 返回航向 A，其它时刻返回不同航向；辅助应取曝光时刻的 A。
    var solver =
        new FrameObservation.Solver(
            camera,
            field,
            t -> {
              double radians = (t >= .999 && t <= 1.001) ? .3 : .9;
              return Optional.of(new Rotation2d(radians));
            });
    var frame = solver.solve(result(1.0, target(1, .5, trf)));
    assertEquals(FrameObservation.SolveStrategy.HEADING_ASSISTED_SINGLE_TAG, frame.solve());
    assertFalse(frame.independentHeading());
    // 辅助 yaw 取曝光历史航向（0.3 rad），不是其它时刻的 0.9。
    assertEquals(.3, frame.yaw(), 1e-6);
  }
}
