// 验证场地装配后的布局、几何边界及联盟换边。
// 所有判断基于布局实际尺寸，避免测试在其他模块写死赛季数据。
package frc.robot.field;

import static org.junit.jupiter.api.Assertions.*;

import java.util.List;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

class FieldTest {
  @Test
  void segmentDistanceClampsProjectionAndHandlesMillimeterSegments() {
    var start = new Translation2d(0, 0);
    var end = new Translation2d(2, 0);

    assertEquals(
        1, FieldNavigationGrid.distanceToSegment(new Translation2d(1, 1), start, end), 1e-12);
    assertEquals(
        1, FieldNavigationGrid.distanceToSegment(new Translation2d(3, 0), start, end), 1e-12);

    var point = new Translation2d(1, 0);

    assertEquals(1, FieldNavigationGrid.distanceToSegment(point, start, start), 1e-12);
    assertEquals(
        1, FieldNavigationGrid.distanceToSegment(point, start, new Translation2d(.001, 0)), 1e-12);
    assertEquals(
        .998,
        FieldNavigationGrid.distanceToSegment(point, start, new Translation2d(.002, 0)),
        1e-12);
  }

  @Test
  void alignmentPoseMovesToRedSideAndBack() {
    assertEquals(new Pose2d(5.259, 1.0215, Rotation2d.PI), FieldConstants.ALIGNMENT_POSE);
    assertEquals(.60, FieldConstants.APPROACH_METERS);
    var blue = new Pose2d(2, -1, Rotation2d.fromRadians(.4));
    for (var field : FieldDefinition.values()) {
      assertSame(blue, FieldTransforms.forAlliance(blue, field, Alliance.BLUE));
      var red = FieldTransforms.forAlliance(blue, field, Alliance.RED);
      assertEquals(-2, red.getX(), 1e-9);
      if (field == FieldDefinition.CRESCENDO) {
        assertEquals(-1, red.getY(), 1e-9);
        assertEquals(Math.PI - .4, red.getRotation().getRadians(), 1e-9);
      } else {
        assertEquals(1, red.getY(), 1e-9);
        assertEquals(blue.rotateBy(Rotation2d.PI), red);
      }
      assertEquals(blue, FieldTransforms.forAlliance(red, field, Alliance.RED));
    }
  }

  @Test
  void boundsUseTheCenterForAllFourFields() {
    for (var definition : FieldDefinition.values()) {
      var field = definition.loadField();
      for (int x : new int[] {-1, 1}) {
        for (int y : new int[] {-1, 1}) {
          double end = x * field.getFieldLength() / 2;
          double side = y * field.getFieldWidth() / 2;
          assertTrue(FieldGeometry.contains(field, end, side, 0));
          assertFalse(FieldGeometry.contains(field, end + x * .001, side, 0));
          assertFalse(FieldGeometry.contains(field, end, side + y * .001, 0));
          assertTrue(FieldGeometry.contains(field, end + x * .001, side, .01));
        }
      }
    }
  }

  @Tag("course")
  @Test
  void approachUsesFrozenTargetAxisAndSkipsWhenAlreadyClose() {
    for (var angle :
        List.of(
            Rotation2d.ZERO, Rotation2d.CCW_90DEG, Rotation2d.PI, Rotation2d.fromDegrees(-179))) {
      for (var alliance : Alliance.values()) {
        var goal =
            FieldTransforms.forAlliance(
                new Pose2d(3, 3, angle), FieldDefinition.PRACTICE, alliance);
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
