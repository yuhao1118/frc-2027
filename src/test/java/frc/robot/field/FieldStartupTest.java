// 开局从原生 Field JSON 恢复完整布局，核对日志中的场地和版型 ID。
// 核对物理标签、场地尺寸和各场地的换边方式。
package frc.robot.field;

import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonArray;
import com.google.gson.JsonParser;
import frc.robot.field.FieldAssembly.Startup;
import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.fields.Field;
import org.wpilib.fields.Field.OriginPosition;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;

class FieldStartupTest {
  @Test
  void replayRequiresMatchingLayoutIdAndValidField() {
    var input = new Startup();
    input.read(FieldDefinition.forWorld("2025"));
    var table = new LogTable(0);
    input.toLog(table);
    var replay = new Startup();
    replay.fromLog(table);

    assertEquals("2025", replay.definition.world());
    assertEquals(input.field.getJson(), table.get("Definition", ""));
    assertEquals(Fields.FRC_2025_REEFSCAPE_WELDED.name(), replay.definition.layoutId());

    var emptyTags = JsonParser.parseString(input.field.getJson()).getAsJsonObject();
    emptyTags.add("field-tags", new JsonArray());

    for (var invalid :
        List.of(emptyTags.toString(), "wpilib=FRC_2025_REEFSCAPE_WELDED", "", "null", "{}")) {
      table.put("Definition", invalid);
      assertThrows(IllegalArgumentException.class, () -> replay.fromLog(table));
    }

    input.toLog(table);
    table.put("World", "unknown");
    assertThrows(IllegalArgumentException.class, () -> replay.fromLog(table));
    input.toLog(table);
    table.put("LayoutId", "FRC_2025_REEFSCAPE_ANDY_MARK");
    assertThrows(IllegalArgumentException.class, () -> replay.fromLog(table));
  }

  @Test
  void replayUsesRecordedTagsAndKeepsTheOriginalJson() {
    var source = new Startup();
    source.read(FieldDefinition.forWorld("practice"));
    var table = new LogTable(0);
    source.toLog(table);
    var json = table.get("Definition", "").replace("\"x\": 0.359", "\"x\": 0.459");
    table.put("Definition", json);

    var replay = new Startup();
    replay.fromLog(table);
    var copy = new LogTable(1);
    replay.toLog(copy);
    assertEquals(json, copy.get("Definition", ""));
    assertEquals(.359, source.field.getTagPose(3).orElseThrow().getX());
    assertEquals(.459, replay.field.getTagPose(3).orElseThrow().getX());
  }

  @Test
  void robotSimulationAndReplayMatchTheOriginalLayouts() throws IOException {
    var counts = Map.of("practice", 14, "2024", 16, "2025", 22, "2026", 32);
    var originals =
        Map.of(
            "practice", Field.loadFromFile(Path.of("src/main/fieldmap/practice/practice-v3.json")),
            "2024", Field.loadField(Fields.FRC_2024_CRESCENDO),
            "2025", Field.loadField(Fields.FRC_2025_REEFSCAPE_WELDED),
            "2026", Field.loadField(Fields.FRC_2026_REBUILT_WELDED));

    for (var world : originals.keySet()) {
      var expected = originals.get(world);
      var source = new Startup();
      source.read(FieldDefinition.forWorld(world));
      var actual = source.definition.loadField();
      assertNotSame(source.field, actual);
      assertEquals(source.field, actual);
      actual.setOrigin(OriginPosition.RED_ALLIANCE_WALL_RIGHT_SIDE);
      assertEquals(Pose3d.ZERO, source.field.getOrigin());
      assertNotEquals(source.field.getOrigin(), actual.getOrigin());

      var table = new LogTable(0);
      source.toLog(table);
      var replay = new Startup();
      replay.fromLog(table);

      assertEquals(expected.getJson(), table.get("Definition", ""));
      assertEquals(expected.getImageResource(), source.field.getImageResource());
      for (var field : List.of(source.field, replay.field)) {
        assertEquals(expected.getName(), field.getName());
        assertEquals(expected.getFieldLength(), field.getFieldLength());
        assertEquals(expected.getFieldWidth(), field.getFieldWidth());
        assertEquals(counts.get(world), field.getTags().size());

        for (var tag : expected.getTags()) {
          int id = tag.getID();
          assertEquals(expected.getTagPose(id), field.getTagPose(id), world + " tag " + id);
        }
      }
    }
  }

  @Test
  void practiceTagsFaceIntoTheCenteredField() {
    var field = NavigationFixture.practiceLayout().field();
    assertEquals(14, field.getTags().size());
    assertEquals(16.518, field.getFieldLength());
    assertEquals(8.043, field.getFieldWidth());
    var post = field.getTagPose(3).orElseThrow();
    assertEquals(.359, post.getX());
    assertEquals(.6715, post.getY());
    assertEquals(.9, post.getZ());
    assertEquals(0, post.getRotation().getZ(), 1e-9);
    assertEquals(8.259, field.getTagPose(1).orElseThrow().getX());
    assertEquals(Math.PI, field.getTagPose(1).orElseThrow().getRotation().getZ(), 1e-9);
  }
}
