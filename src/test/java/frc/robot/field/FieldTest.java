// 验证场地装配后的布局、几何边界及联盟换边。
// 所有判断基于布局实际尺寸，避免测试在其他模块写死赛季数据。
package frc.robot.field;

import static org.junit.jupiter.api.Assertions.*;

import choreo.util.ChoreoAllianceFlipUtil;
import frc.robot.pathplanning.input.NavigationGrid;
import java.util.List;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

class FieldTest {
  @Test
  void segmentDistanceClampsProjectionAndHandlesMillimeterSegments() {
    var start = new Translation2d(0, 0);
    var end = new Translation2d(2, 0);

    assertEquals(1, NavigationGrid.distanceToSegment(new Translation2d(1, 1), start, end), 1e-12);
    assertEquals(1, NavigationGrid.distanceToSegment(new Translation2d(3, 0), start, end), 1e-12);

    var point = new Translation2d(1, 0);

    assertEquals(1, NavigationGrid.distanceToSegment(point, start, start), 1e-12);
    assertEquals(
        1, NavigationGrid.distanceToSegment(point, start, new Translation2d(.001, 0)), 1e-12);
    assertEquals(
        .998, NavigationGrid.distanceToSegment(point, start, new Translation2d(.002, 0)), 1e-12);
  }

  @Test
  void alignmentPoseMovesToRedSideAndBack() {
    try (var layout = NavigationFixture.practiceLayout()) {
      assertEquals(new Pose2d(3, 3, Rotation2d.ZERO), FieldConstants.ALIGNMENT_POSE);
      assertEquals(.60, FieldConstants.APPROACH_METERS);

      var red = FieldTransforms.forAlliance(FieldConstants.ALIGNMENT_POSE, true);

      assertRotatedAboutFieldCenter(
          FieldConstants.ALIGNMENT_POSE, red, ChoreoAllianceFlipUtil.getFlipper());
      assertEquals(FieldConstants.ALIGNMENT_POSE, FieldTransforms.forAlliance(red, true));
    }
  }

  // 换边即绕场心旋转 180°：位置关于场心对称，朝向相差 180°。
  private static void assertRotatedAboutFieldCenter(
      Pose2d blue, Pose2d red, ChoreoAllianceFlipUtil.Flipper flipper) {
    assertEquals(flipper.getFieldLength(), blue.getX() + red.getX(), 1e-9);
    assertEquals(flipper.getFieldWidth(), blue.getY() + red.getY(), 1e-9);

    double headingChange = Math.abs(blue.getRotation().minus(red.getRotation()).getRadians());
    assertEquals(Math.PI, headingChange, 1e-9);
  }

  @Tag("course")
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
