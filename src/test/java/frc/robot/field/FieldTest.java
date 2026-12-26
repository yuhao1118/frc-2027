// 验证场地装配后的布局、几何边界及联盟换边。
// 所有判断基于布局实际尺寸，避免测试在其他模块写死赛季数据。
package frc.robot.field;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import choreo.util.ChoreoAllianceFlipUtil;
import frc.robot.Constants.Mode;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

class FieldTest {
  @Test
  void segmentDistanceClampsProjectionAndHandlesMillimeterSegments() {
    var start = new Translation2d(0, 0);
    var end = new Translation2d(2, 0);
    assertEquals(1, FieldGeometry.distanceToSegment(new Translation2d(1, 1), start, end), 1e-12);
    assertEquals(1, FieldGeometry.distanceToSegment(new Translation2d(3, 0), start, end), 1e-12);
    var point = new Translation2d(1, 0);
    assertEquals(1, FieldGeometry.distanceToSegment(point, start, start), 1e-12);
    assertEquals(
        1, FieldGeometry.distanceToSegment(point, start, new Translation2d(.001, 0)), 1e-12);
    assertEquals(
        .998, FieldGeometry.distanceToSegment(point, start, new Translation2d(.002, 0)), 1e-12);
  }

  @Test
  void layoutRoundTripPreservesFullTagPoses(@TempDir Path temp) throws Exception {
    var source = FieldAssembly.create();
    var file = temp.resolve("field.json");
    source.serialize(file);
    var loaded = Field.loadFromFile(file);
    assertEquals(source.getFieldLength(), loaded.getFieldLength(), 1e-9);
    assertEquals(source.getFieldWidth(), loaded.getFieldWidth(), 1e-9);
    assertEquals(FieldGeometry.tagIds(source), FieldGeometry.tagIds(loaded));
    for (var tag : source.getTags()) {
      assertEquals(tag.getPose(), loaded.getTagPose(tag.getID()).orElseThrow());
    }
    assertTrue(source.getTags().stream().anyMatch(tag -> tag.getPose().getZ() > 0));
  }

  @Test
  void geometryUsesLayoutDimensions() {
    var field = FieldAssembly.create();
    double length = field.getFieldLength();
    double width = field.getFieldWidth();
    assertTrue(FieldGeometry.contains(field, -.5, width + .5, .5));
    assertFalse(FieldGeometry.contains(field, length + .501, width, .5));
    assertFalse(FieldGeometry.contains(field, 0, -.501, .5));
  }

  @Test
  void choreoFlipperMatchesLoadedField() {
    try (var layout = FieldAssembly.start(Mode.COMBAT_A)) {
      var field = layout.field();
      var flipper = ChoreoAllianceFlipUtil.getFlipper();
      assertEquals(field.getFieldLength(), flipper.getFieldLength(), 1e-3);
      assertEquals(field.getFieldWidth(), flipper.getFieldWidth(), 1e-3);
    }
  }

  @Test
  void alignmentPoseMovesToRedSideAndBack() {
    try (var layout = NavigationFixture.practiceLayout()) {
      var blue = layout.alignmentPose().orElseThrow();
      assertEquals(new Pose2d(3, 3, Rotation2d.ZERO), blue);
      assertEquals(.60, layout.approachMeters());
      var red = FieldTransforms.forAlliance(blue, true);
      assertRotatedAboutFieldCenter(blue, red, ChoreoAllianceFlipUtil.getFlipper());
      assertEquals(blue, FieldTransforms.forAlliance(red, true));
    }
  }

  @Test
  void historicalFieldsNeverInheritPracticeAlignment() {
    for (String year : List.of("2024", "2025", "2026")) {
      try (var layout = FieldAssembly.start(FieldDefinition.forWorld(year, "").layoutId())) {
        assertTrue(layout.alignmentPose().isEmpty(), year);
      }
    }
  }

  @Test
  void redTrajectoryRotatesAboutFieldCenter() {
    var flipper = ChoreoAllianceFlipUtil.getFlipper();
    var blue = turningTrajectory();
    var red = FieldTransforms.forAlliance(blue, true);
    assertEquals(blue, FieldTransforms.forAlliance(blue, false));
    assertEquals(blue.samples().size(), red.samples().size());
    for (int i = 0; i < blue.samples().size(); i++) {
      var blueSample = blue.samples().get(i);
      var redSample = red.samples().get(i);
      assertRotatedAboutFieldCenter(blueSample.getPose(), redSample.getPose(), flipper);
      // 旋转保持转弯方向，只有平动速度反向；左右镜像会让转弯方向也反过来。
      assertEquals(-blueSample.vx, redSample.vx, 1e-9);
      assertEquals(-blueSample.vy, redSample.vy, 1e-9);
      assertEquals(blueSample.omega, redSample.omega, 1e-9);
    }
  }

  // 带横向速度和持续左转的采样序列，用来区分旋转与左右镜像。
  private static Trajectory<SwerveSample> turningTrajectory() {
    var samples = new ArrayList<SwerveSample>();
    for (int i = 0; i <= 20; i++) {
      samples.add(
          new SwerveSample(
              i * 0.1,
              1 + 0.05 * i,
              2 + 0.03 * i,
              0.02 * i,
              0.5,
              0.3,
              0.4,
              0,
              0,
              0,
              new double[4],
              new double[4]));
    }
    return new Trajectory<>("test", samples, List.of(0), List.of());
  }

  // 换边即绕场心旋转 180°：位置关于场心对称，朝向相差 180°。
  private static void assertRotatedAboutFieldCenter(
      Pose2d blue, Pose2d red, ChoreoAllianceFlipUtil.Flipper flipper) {
    assertEquals(flipper.getFieldLength(), blue.getX() + red.getX(), 1e-9);
    assertEquals(flipper.getFieldWidth(), blue.getY() + red.getY(), 1e-9);
    double headingChange = Math.abs(blue.getRotation().minus(red.getRotation()).getRadians());
    assertEquals(Math.PI, headingChange, 1e-9);
  }

  @Test
  void hysteresisOnlySwitchesBeyondMargin() {
    assertFalse(FieldTransforms.shouldSwitch(2, 2, .5));
    assertFalse(FieldTransforms.shouldSwitch(2, 1.5, .5));
    assertTrue(FieldTransforms.shouldSwitch(2, 1.49, .5));
    for (double cost : new double[] {1.98, 2.02, 1.99, 2.0}) {
      assertFalse(FieldTransforms.shouldSwitch(2, cost, .05));
    }
  }

  @Test
  void approachUsesFrozenTargetAxisAndSkipsWhenAlreadyClose() {
    for (var angle :
        List.of(
            Rotation2d.ZERO, Rotation2d.CCW_90DEG, Rotation2d.PI, Rotation2d.fromDegrees(-179))) {
      for (boolean red : new boolean[] {false, true}) {
        var goal = FieldTransforms.forAlliance(new Pose2d(3, 3, angle), red);
        var heading = goal.getRotation();
        var start =
            new Pose2d(goal.getX() - heading.getCos(), goal.getY() - heading.getSin(), heading);
        var approach = FieldTransforms.firstTarget(start, goal, .6);
        assertEquals(-.6, approach.relativeTo(goal).getX(), 1e-9);
        assertEquals(0, approach.relativeTo(goal).getY(), 1e-9);
        assertEquals(goal, FieldTransforms.firstTarget(start, goal, 0));
        assertEquals(goal, FieldTransforms.firstTarget(goal, goal, .6));
        assertEquals(goal, FieldTransforms.firstTarget(approach.interpolate(goal, .5), goal, .6));
      }
    }
  }
}
