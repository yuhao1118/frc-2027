// 核对机器人、协处理器和物理练习场使用同一组标签与坐标。
// 布局分别走 WPILib 文件入口和当前 PhotonVision 配置的 Jsonb 入口。
package frc.robot.course;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldDefinition;
import io.avaje.jsonb.Jsonb;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.photonvision.PhotonPoseEstimator;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Transform3d;
import practice.Practice;

class CourseAssetTest {
  @Tag("course")
  @Test
  void sameTagsInRobotAndCoprocessor() throws Exception {
    var json = Path.of("src/main/fieldmap/practice/practice-v3.json");
    var pv = Jsonb.instance().type(Field.class).fromJson(Files.readString(json));
    var estimator = new PhotonPoseEstimator(pv, new Transform3d());

    for (var field :
        List.of(
            FieldDefinition.forWorld("practice").loadField(),
            Field.loadFromFile(json),
            estimator.getFieldTags())) {
      assertEquals("practice-v3", field.getName());
      assertEquals("frc", field.program);
      assertEquals(16.518, field.getFieldLength());
      assertEquals(8.043, field.getFieldWidth());
      assertEquals(14, field.getTags().size());

      for (int id = 1; id <= 14; id++) {
        var tag = field.getTagPose(id).orElseThrow();

        assertEquals(pv.getTagPose(id).orElseThrow(), tag);
        assertEquals(0, tag.getRotation().getX(), 1e-8);
        assertEquals(0, tag.getRotation().getY(), 1e-8);
      }

      assertEquals(.0215, field.getTagPose(1).orElseThrow().getY());
      assertEquals(-Practice.LENGTH / 2, field.getTagPose(10).orElseThrow().getX());
      assertEquals(-Practice.WIDTH / 2, field.getTagPose(14).orElseThrow().getY());
    }
  }
}
