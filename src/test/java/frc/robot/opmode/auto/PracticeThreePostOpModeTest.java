// 按实体放线核对四场的具名位置、车头和两个端点偏置。
// 三桩顺序用整车场景独立核对，点间直线另查现有栅格。
package frc.robot.opmode.auto;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldConstants;
import frc.robot.field.FieldDefinition;
import frc.robot.field.NavigationFixture;
import java.awt.geom.Line2D;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

class PracticeThreePostOpModeTest {
  @Test
  void marksMatchTheCourseMeasuredFromTheBlueWall() {
    for (var field : FieldDefinition.values()) {
      var layout = field.loadField();
      double x = layout.getFieldLength() / 2 - 2;
      double y = layout.getFieldWidth() / 2 - 5;
      var p = FieldConstants.threePostMarks(field);
      assertEquals(new Pose2d(x + .92, y, Rotation2d.fromDegrees(-90)), p.aLeft());
      assertEquals(new Pose2d(x, y - 1, Rotation2d.PI), p.aTop());
      assertEquals(new Pose2d(x - 1, y, Rotation2d.fromDegrees(90)), p.aRight());
      assertEquals(new Pose2d(x, y + 1, Rotation2d.ZERO), p.aBottom());
      assertEquals(new Pose2d(x - 2, y + 1, Rotation2d.PI), p.bBottom());
      assertEquals(new Pose2d(x - 3, y, Rotation2d.fromDegrees(-90)), p.bRight());
      assertEquals(new Pose2d(x - 2, y - 1, Rotation2d.ZERO), p.bTop());
      assertEquals(new Pose2d(x - 4, y - 1, Rotation2d.PI), p.cTop());
      assertEquals(new Pose2d(x - 4.92, y, Rotation2d.fromDegrees(90)), p.cRight());
      assertEquals(new Pose2d(x - 4, y + 1, Rotation2d.ZERO), p.cBottom());
    }
  }

  @Test
  void allMarksAreClearButThePostsAndShortcutsAreNot() {
    var grid = NavigationFixture.practice();
    var p = FieldConstants.threePostMarks(FieldDefinition.PRACTICE);
    var perimeter =
        List.of(
            p.aLeft(),
            p.aTopLeft(),
            p.aTop(),
            p.aTopRight(),
            p.aRight(),
            p.aBottomRight(),
            p.aBottom(),
            p.aBottomLeft(),
            p.bBottomLeft(),
            p.bBottom(),
            p.bBottomRight(),
            p.bRight(),
            p.bTopRight(),
            p.bTop(),
            p.bTopLeft(),
            p.cTopLeft(),
            p.cTop(),
            p.cTopRight(),
            p.cRight(),
            p.cBottomRight(),
            p.cBottom());
    for (var mark : perimeter) {
      assertTrue(grid.isCellFree(mark.getTranslation()), mark.toString());
    }
    for (double x : List.of(6.259, 4.259, 2.259)) {
      assertFalse(grid.isCellFree(new Translation2d(x, -.9785)));
      assertFalse(grid.isSegmentFree(new Translation2d(x, -1.9785), new Translation2d(x, .0215)));
    }
    assertFalse(grid.isSegmentFree(p.aLeft().getTranslation(), p.aTop().getTranslation()));
    assertFalse(grid.isSegmentFree(p.cRight().getTranslation(), p.cBottom().getTranslation()));
  }

  @Test
  void firstTurnClearsThePhysicalPostEvenWhereTheWholeGridCellIsNotFree() {
    var p = FieldConstants.threePostMarks(FieldDefinition.PRACTICE);
    var diagonal = p.aTopLeft();
    assertEquals(1, diagonal.getTranslation().getDistance(new Translation2d(6.259, -.9785)), 1e-9);
    // followPath 沿给定弦线跟随。首段穿过的边缘格并非整格可通行，按实体量距。
    for (var end : List.of(p.aLeft(), p.aTop())) {
      double distance =
          Line2D.ptSegDist(end.getX(), end.getY(), diagonal.getX(), diagonal.getY(), 6.259, -.9785);
      assertTrue(distance >= .12 + .913872 / Math.sqrt(2) + .05);
    }
  }
}
