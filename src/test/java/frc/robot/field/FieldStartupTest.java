// 开局从原生 Field JSON 恢复完整布局，版型不符时拒绝换边。
// 训练版核对物理标签、场地尺寸及原生变换关闭后的隔离。
package frc.robot.field;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import choreo.util.ChoreoAllianceFlipUtil;
import frc.robot.field.FieldAssembly.Startup;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class FieldStartupTest {
  @Test
  void recordedWorldAndFenceMustAgreeBeforeChangingFlipper() {
    var prior = ChoreoAllianceFlipUtil.getFlipper();
    var input = new Startup();
    input.read(FieldDefinition.forWorld("2025"));
    var table = new LogTable(0);
    input.toLog(table);
    var replay = new Startup();
    replay.fromLog(table);

    assertEquals("2025", replay.definition.world());
    assertEquals(input.field.getJson(), table.get("Definition", ""));
    assertEquals(Fields.FRC_2025_REEFSCAPE_WELDED.name(), replay.definition.layoutId());

    table.put("Definition", Fields.FRC_2025_REEFSCAPE_ANDY_MARK.getJson());
    assertThrows(IllegalArgumentException.class, () -> replay.fromLog(table));
    table.put("Definition", "wpilib=FRC_2025_REEFSCAPE_WELDED");
    assertThrows(IllegalArgumentException.class, () -> replay.fromLog(table));

    input.toLog(table);
    table.put("LayoutId", "FRC_2025_REEFSCAPE_ANDY_MARK");
    assertThrows(IllegalArgumentException.class, () -> replay.fromLog(table));
    assertSame(prior, ChoreoAllianceFlipUtil.getFlipper());
  }

  @Test
  void replayUsesRecordedTagsAndKeepsTheOriginalJson() {
    var source = new Startup();
    source.read(FieldDefinition.forWorld("practice"));
    var table = new LogTable(0);
    source.toLog(table);
    var json = table.get("Definition", "").replace("\"x\": 7.9", "\"x\": 7.8");
    table.put("Definition", json);

    var replay = new Startup();
    replay.fromLog(table);
    var copy = new LogTable(1);
    replay.toLog(copy);
    assertEquals(json, copy.get("Definition", ""));
    assertEquals(7.9, source.field.getTagPose(3).orElseThrow().getX());
    assertEquals(7.8, replay.field.getTagPose(3).orElseThrow().getX());
  }

  @Test
  void allRecordedLayoutsRecoverTheOriginalTagsAndDimensions() {
    var counts = Map.of("practice", 14, "2024", 16, "2025", 22, "2026", 32);

    for (var world : counts.keySet()) {
      var source = new Startup();
      source.read(FieldDefinition.forWorld(world));
      var table = new LogTable(0);
      source.toLog(table);
      var replay = new Startup();
      replay.fromLog(table);

      assertEquals(source.field.getFieldLength(), replay.field.getFieldLength());
      assertEquals(source.field.getFieldWidth(), replay.field.getFieldWidth());
      assertEquals(counts.get(world), source.field.getTags().size());
      assertEquals(counts.get(world), replay.field.getTags().size());

      for (var tag : source.field.getTags()) {
        int id = tag.getID();
        assertEquals(
            source.field.getTagPose(id), replay.field.getTagPose(id), world + " tag " + id);
      }
    }
  }

  @Test
  void historicalLayoutsRestoreTheRobotAndWheelForcesAcrossBothSides() {
    var original = ChoreoAllianceFlipUtil.getFlipper();
    var blue =
        new SwerveSample(
            1, 2, 1, .4, 2, 3, .7, 4, 5, .6, new double[] {1, 2, 3, 4}, new double[] {5, 6, 7, 8});

    for (var season :
        List.of(
            Fields.FRC_2024_CRESCENDO,
            Fields.FRC_2025_REEFSCAPE_WELDED,
            Fields.FRC_2026_REBUILT_WELDED)) {
      var definition = FieldDefinition.forWorld(season.season);
      assertEquals(season.name(), definition.layoutId());

      try (var loaded = NavigationFixture.layout(season.season)) {
        var field = loaded.field();
        var red = blue.flipped();
        var preview = FieldTransforms.forAlliance(blue.getPose(), true);

        assertEquals(field.getFieldLength() - 2, red.x, 1e-9);
        assertEquals(preview, red.getPose());
        assertEquals(-2, red.vx, 1e-9);

        if (season == Fields.FRC_2024_CRESCENDO) {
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

    try (var scene = NavigationFixture.practiceLayout()) {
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
