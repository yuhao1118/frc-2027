// 启动记录按布局标识恢复，只有完全缺表的旧日志可以走历史默认值。
// 训练版核对物理标签、场地尺寸及原生变换关闭后的隔离。
package frc.robot.field;

import static org.junit.jupiter.api.Assertions.*;

import choreo.util.ChoreoAllianceFlipUtil;
import frc.robot.field.FieldAssembly.Startup;
import org.frcsim.course.Course;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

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
    missingSchema.put("LayoutId", Course.VERSION);
    assertThrows(IllegalArgumentException.class, () -> input.fromLog(missingSchema));
    var future = new LogTable(0);
    future.put("Schema", 2);
    future.put("LayoutId", Course.VERSION);
    assertThrows(IllegalArgumentException.class, () -> input.fromLog(future));
    var current = new LogTable(0);
    new Startup(Course.VERSION).toLog(current);
    input.fromLog(current);
    assertEquals(Course.VERSION, input.layout);
    assertThrows(IllegalArgumentException.class, () -> FieldAssembly.start("unknown"));
    var mismatch =
        assertThrows(
            IllegalArgumentException.class,
            () -> FieldAssembly.start("practice-v2", CourseField.create()));
    assertTrue(mismatch.getMessage().contains("practice-v2"));
    assertTrue(mismatch.getMessage().contains(Course.VERSION));
  }

  @Test
  void practiceUsesBlueCoordinatesAndRestoresPreviousTransform() {
    var prior = ChoreoAllianceFlipUtil.getFlipper();
    try (var scene = FieldAssembly.start(Course.VERSION, CourseField.create())) {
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
