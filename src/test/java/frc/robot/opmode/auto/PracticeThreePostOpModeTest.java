// 按实体放线核对四场的具名位置、车头和两个端点偏置。
// 三桩顺序用整车场景独立核对，点间直线另查现有栅格。
package frc.robot.opmode.auto;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldConstants.ThreePostMarks;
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
      var marks = new ThreePostMarks(field);
      assertEquals(new Pose2d(x + .92, y, Rotation2d.fromDegrees(-90)), marks.aLeft);
      assertEquals(new Pose2d(x, y - 1, Rotation2d.PI), marks.aTop);
      assertEquals(new Pose2d(x - 1, y, Rotation2d.fromDegrees(90)), marks.aRight);
      assertEquals(new Pose2d(x, y + 1, Rotation2d.ZERO), marks.aBottom);
      assertEquals(new Pose2d(x - 2, y + 1, Rotation2d.PI), marks.bBottom);
      assertEquals(new Pose2d(x - 3, y, Rotation2d.fromDegrees(-90)), marks.bRight);
      assertEquals(new Pose2d(x - 2, y - 1, Rotation2d.ZERO), marks.bTop);
      assertEquals(new Pose2d(x - 4, y - 1, Rotation2d.PI), marks.cTop);
      assertEquals(new Pose2d(x - 4.92, y, Rotation2d.fromDegrees(90)), marks.cRight);
      assertEquals(new Pose2d(x - 4, y + 1, Rotation2d.ZERO), marks.cBottom);
    }
  }

  @Test
  void allMarksAreClearButThePostsAndShortcutsAreNot() {
    var grid = NavigationFixture.practice();
    var marks = new ThreePostMarks(FieldDefinition.PRACTICE);
    var perimeter =
        List.of(
            marks.aLeft,
            marks.aTopLeft,
            marks.aTop,
            marks.aTopRight,
            marks.aRight,
            marks.aBottomRight,
            marks.aBottom,
            marks.aBottomLeft,
            marks.bBottomLeft,
            marks.bBottom,
            marks.bBottomRight,
            marks.bRight,
            marks.bTopRight,
            marks.bTop,
            marks.bTopLeft,
            marks.cTopLeft,
            marks.cTop,
            marks.cTopRight,
            marks.cRight,
            marks.cBottomRight,
            marks.cBottom);
    for (var mark : perimeter) {
      assertTrue(grid.isCellFree(mark.getTranslation()), mark.toString());
    }
    for (double x : List.of(6.259, 4.259, 2.259)) {
      assertFalse(grid.isCellFree(new Translation2d(x, -.9785)));
      assertFalse(grid.isSegmentFree(new Translation2d(x, -1.9785), new Translation2d(x, .0215)));
    }
    assertFalse(grid.isSegmentFree(marks.aLeft.getTranslation(), marks.aTop.getTranslation()));
    assertFalse(grid.isSegmentFree(marks.cRight.getTranslation(), marks.cBottom.getTranslation()));
  }

  @Test
  void firstTurnClearsThePhysicalPostEvenWhereTheWholeGridCellIsNotFree() {
    var marks = new ThreePostMarks(FieldDefinition.PRACTICE);
    var diagonal = marks.aTopLeft;
    assertEquals(1, diagonal.getTranslation().getDistance(new Translation2d(6.259, -.9785)), 1e-9);
    // followPath 沿给定弦线跟随。首段穿过的边缘格并非整格可通行，按实体量距。
    for (var end : List.of(marks.aLeft, marks.aTop)) {
      double distance =
          Line2D.ptSegDist(end.getX(), end.getY(), diagonal.getX(), diagonal.getY(), 6.259, -.9785);
      assertTrue(distance >= .12 + .913872 / Math.sqrt(2) + .05);
    }
  }
}
