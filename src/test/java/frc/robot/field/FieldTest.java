// 验证场地装配后的布局、几何边界及联盟转换。
// 所有判断基于布局实际尺寸，避免测试在其他模块写死赛季数据。
package frc.robot.field;

import static org.junit.jupiter.api.Assertions.*;

import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.fields.Field;

class FieldTest {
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
  void geometryAndAlignmentUseLayoutDimensions() {
    var field = FieldAssembly.create();
    double length = field.getFieldLength();
    double width = field.getFieldWidth();
    assertTrue(FieldGeometry.contains(field, -.5, width + .5, .5));
    assertFalse(FieldGeometry.contains(field, length + .501, width, .5));
    assertFalse(FieldGeometry.contains(field, 0, -.501, .5));
    var blue = FieldTransforms.alignmentPose(field, false);
    var red = FieldTransforms.alignmentPose(field, true);
    assertEquals(length - blue.getX(), red.getX(), 1e-9);
    assertEquals(blue.getY(), red.getY(), 1e-9);
    assertEquals(blue, FieldTransforms.mirror(red, true, length));
  }
}
