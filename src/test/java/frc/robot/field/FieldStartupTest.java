// 启动记录按布局标识恢复，只有完全缺表的旧日志可以走历史默认值。
// 训练版核对物理标签、场地尺寸及原生变换关闭后的隔离。
package frc.robot.field;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import choreo.util.ChoreoAllianceFlipUtil;
import frc.robot.field.FieldAssembly.Startup;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import practice.Practice;

class FieldStartupTest {
  @Test
  void requiresBothFieldsOrNeither() {
    var input = new Startup(null);
    var table = new LogTable(0);
    input.fromLog(table);
    assertEquals("FRC_2026_REBUILT_WELDED", input.layout);
    table.put("Schema", 1);
    assertThrows(IllegalArgumentException.class, () -> input.fromLog(table));
    var missingSchema = new LogTable(0);
    missingSchema.put("LayoutId", Practice.VERSION);
    assertThrows(IllegalArgumentException.class, () -> input.fromLog(missingSchema));
    var future = new LogTable(0);
    future.put("Schema", 3);
    future.put("LayoutId", Practice.VERSION);
    assertThrows(IllegalArgumentException.class, () -> input.fromLog(future));
    var current = new LogTable(0);
    new Startup(Practice.VERSION).toLog(current);
    input.fromLog(current);
    assertEquals(Practice.VERSION, input.layout);
    assertEquals(2, input.schema);
    current.put("Schema", 1);
    input.fromLog(current);
    assertEquals(1, input.schema);
    assertThrows(IllegalArgumentException.class, () -> FieldAssembly.start("unknown"));
    var mismatch =
        assertThrows(IllegalArgumentException.class, () -> FieldAssembly.start("practice-v2"));
    assertTrue(mismatch.getMessage().contains("practice-v2"));
    assertTrue(mismatch.getMessage().contains(Practice.VERSION));
  }

  @Test
  void shortCourseRestoresOnlyItsLocalTagsAndRejectsMixedSchemas() {
    var input = new Startup(Practice.VERSION);
    input.schema = 3;
    var table = new LogTable(0);
    input.toLog(table);
    var replay = new Startup(null);
    replay.fromLog(table);
    try (var scene = FieldAssembly.start(replay.layout, replay.schema == 3)) {
      assertTrue(scene.shortCourse());
      assertEquals(4, scene.field().getTags().size());
      for (int id : new int[] {3, 4, 11, 12}) assertTrue(scene.field().getTagPose(id).isPresent());
    }
    table.put("LayoutId", Season.REEFSCAPE.id());
    assertThrows(IllegalArgumentException.class, () -> replay.fromLog(table));
    table.put("LayoutId", Practice.VERSION);
    table.put("Course", "unknown");
    assertThrows(IllegalArgumentException.class, () -> replay.fromLog(table));
    table.put("Schema", 2);
    assertThrows(IllegalArgumentException.class, () -> replay.fromLog(table));
    assertThrows(
        IllegalArgumentException.class, () -> FieldAssembly.start(Season.REEFSCAPE.id(), true));
  }

  @Test
  void historicalLayoutsRestoreTheRobotAndWheelForcesAcrossBothSides() {
    var original = ChoreoAllianceFlipUtil.getFlipper();
    var blue =
        new SwerveSample(
            1, 2, 1, .4, 2, 3, .7, 4, 5, .6, new double[] {1, 2, 3, 4}, new double[] {5, 6, 7, 8});
    for (var season : Season.values()) {
      try (var loaded = FieldAssembly.start(season.id())) {
        assertEquals(season.id(), loaded.layoutId());
        assertTrue(loaded.supportsNavigation());
        var field = loaded.field();
        var red = blue.flipped();
        var preview = FieldTransforms.forAlliance(blue.getPose(), true);
        assertEquals(field.getFieldLength() - 2, red.x, 1e-9);
        assertEquals(preview, red.getPose());
        assertEquals(-2, red.vx, 1e-9);
        if (season == Season.CRESCENDO) {
          assertEquals(1, red.y, 1e-9);
          assertEquals(3, red.vy, 1e-9);
          assertEquals(-.7, red.omega, 1e-9);
          assertEquals(Math.PI - .4, preview.getRotation().getRadians(), 1e-9);
          assertArrayEquals(new double[] {-2, -1, -4, -3}, red.moduleForcesX());
          assertArrayEquals(new double[] {6, 5, 8, 7}, red.moduleForcesY());
        } else {
          assertEquals(field.getFieldWidth() - 1, red.y, 1e-9);
          assertEquals(-3, red.vy, 1e-9);
          assertEquals(.7, red.omega, 1e-9);
          assertEquals(
              0, preview.getRotation().minus(new Rotation2d(.4 + Math.PI)).getRadians(), 1e-9);
          assertArrayEquals(new double[] {-1, -2, -3, -4}, red.moduleForcesX());
          assertArrayEquals(new double[] {-5, -6, -7, -8}, red.moduleForcesY());
        }
        var restored = red.flipped();
        assertEquals(blue.getPose(), restored.getPose());
        assertArrayEquals(blue.moduleForcesX(), restored.moduleForcesX());
        assertArrayEquals(blue.moduleForcesY(), restored.moduleForcesY());
      }
      assertSame(original, ChoreoAllianceFlipUtil.getFlipper());
    }
  }

  @Test
  void practiceUsesBlueCoordinatesAndRestoresPreviousTransform() {
    var prior = ChoreoAllianceFlipUtil.getFlipper();
    try (var scene = FieldAssembly.start(Practice.VERSION)) {
      assertEquals(Practice.VERSION, scene.layoutId());
      assertTrue(scene.supportsNavigation());
      var field = scene.field();
      assertEquals(14, field.getTags().size());
      assertEquals(16.518, field.getFieldLength());
      assertEquals(8.043, field.getFieldWidth());
      var post = field.getTagPose(3).orElseThrow();
      assertEquals(7.9, post.getX());
      assertEquals(3.35, post.getY());
      assertEquals(.9, post.getZ());
      assertEquals(Math.PI, post.getRotation().getZ(), 1e-9);
      var red = FieldTransforms.forAlliance(new Pose2d(2, 1, Rotation2d.ZERO), true);
      assertEquals(14.518, red.getX(), 1e-8);
      assertEquals(7.043, red.getY(), 1e-8);
    }
    assertSame(prior, ChoreoAllianceFlipUtil.getFlipper());
  }
}
